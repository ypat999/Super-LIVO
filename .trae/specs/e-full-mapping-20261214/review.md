# Super-LIVO 方案 E 全路线建设 - Independent Review

## Review R1

- **Result**: `fail`
- **Evidence**: 独立只读审查发现 FL2 嵌套外参未加载、光度目标相机旋转错误；同时指出关键帧请求数与实际数不一致、Livox 时基未证实、留出样本过少。
- **Actionable findings**:
  - I-1: `extrinsic_yaml` 未解析 `laserMapping.ros__parameters.extrin_calib`，Bright 实际使用单位 `T_il`。已修复为递归选择该节点，缺失/非法外参直接报错，并增加真实配置回归。
  - I-2: `worldPointToTargetCamera` 的手写四元数逆旋转与 `T_ic` 方向不一致。已改用 Eigen 归一化四元数旋转和 `T_ci=T_ic^-1`，但仍需独立复核。
  - I-3: 关键帧因轨迹缺口被静默跳过。已输出 requested/accepted/skipped 计数；真实 run `geom12_fixed_r9` 为 6/6，无跳过。
  - I-4: 留出视觉观测虽未进入三角化/BA，但只有 1 个观测，不能称为独立改善证据。交付报告已明确限制。
  - I-5: 旧真实结果使用错误外参，已标记无效并用 `geom12_fixed_r9`/`color12_fixed_r9` 重跑。
- **Advisory**: PCD 记录布局、点数和默认不去重通过；留一扫描与 `p_i_reference` 的 kf 归属通过；校正插值方向正确但区间边界需继续验证。

## Review R2

- **Result**: `blocked`
- **Evidence**: 修复后 Release 构建成功，28 tests 全过；Bright 正确外参几何窗口与彩色 PCD 已重新生成。全路线中的真实光度、E07 标定精化、真实回环/全局 BA、完整遮挡与网格、RTK/NTU/多数据集重复性尚未达到可独立验收状态，且部分数据缺失。
- **Blocked By**: 全路线验收需要额外真实数据、独立参考、更多视觉/回环序列与多轮实验；这些不是本轮代码单元测试可以替代的证据。
- **Resume When**: 提供 RTK/NTU/自采数据和独立几何参考，并完成真实视觉留出集、光度、标定、回环与全局重建实验后，开启新的独立审查。

## Review R3 — 2026-12-16 阶段一工程收口 / 阶段二门禁

- **Result**: `blocked`（不是最终 R3 验收；阶段一接口与自动测试通过，阶段二真实数据收益未证实）。
- **阶段一证据**：`--optimized-pcd` 已进入正式 E 源码，完整 `(scan_id,point_id,timestamp)` 匹配、全量校验后提交、显式 scan 映射和审计字段齐备。Release 构建及 CTest 8/8 通过；真实 80 scans / 1,746,485 点窗口两种 ID 模式逐 float 一致。Retail FL2 工作真值、同源 provenance、ATE/RPE、地图 NN 和重复运行汇总工具已固化；关键交付 SHA-256 复核未变。
- **阶段二证据**：IMU 初始化/bias 诊断、首速度、显式 KF 图像吸附和 holdout 选择缺陷已修复。r279 四个冻结消融变体共享 3,388 训练与 5,635 holdout 观测，8/8 IMU 区间成功；但 LiDAR holdout 平均略恶化，联合方案 RMSE 尾部恶化，IMU 与无 IMU 差异很小，视觉位姿/地标耦合异常仍显著。只有一个真实窗口，尚无跨窗口/重复运行稳定性证据。
- **阻塞项**：不得把训练 cost 下降、v2 同源轨迹差或单个窗口中位改善写成联合几何/视觉/IMU 的稳定精度收益；E01–E03 全套合成恢复、真实多窗口泛化、完整 PCD 精度评价和跨数据集重复性尚未完成。
- **恢复条件**：在 88–96、96–104 s 及重复运行中复用同一冻结观测集，完成共同 holdout、跨节点几何、轨迹与异常轨道归因；达到预设稳定改善后再开启光度 BA/标定精化阶段。归档清理仍需逐项资产清单与授权，本轮未删除旧实验。
- **详细记录**：`tasks.md` 的 `r276 阶段一` 与 `r276–r279 阶段二` 段落。

## Review R3 Update — r280–r338 全路线工程推进与最终门禁

- **Result**: `blocked`。不能写成“六阶段全部完成/验收通过”。已完成可复现冻结输入、正确 Retail `T_il`、三窗口共同 holdout、LiDAR 深度因子、光度合成验证、真实回环验证/PGO、颜色逐点溯源、可选表面和 Bright 短窗重复；真实精度与若干全段验收项仍未通过或未执行。
- **标定纠错**：r280–r309 的 `T_il=0` 是 E 配置漏给 `extrinsic_yaml`，官方值为 `[0.04165,0.02326,-0.0284]`。r313–r315 已用正确外参重跑；旧 IMU/视觉绝对指标仅保留为错误配置对照。后续所有结论必须引用正确标定的新运行。
- **阶段二**：全量原始几何证实错误单目深度是异常尾部的重要来源，但加入一维 LiDAR 深度先验后，三窗口 LV RMSE 相对普通 LV 为 `3.8905/3.1777/1.2713`，差值 `+0.0174/−0.0131/−0.0170 px`，`gate_passed=false`。证据：`e04_geometry_ba/r320_stage2_paired_summary.json`。
- **阶段三**：光度因子通过多 patch 位姿、gain/bias、遮挡零信息量测试；r324 有 1904 个真实 residual blocks，但初始灰度误差大且优化后 holdout 恶化，未采用。数值外参求解具备信息/步长审计，时间精化和独立时间戳 holdout 未完成，故禁止自动回写。
- **阶段四**：r329 接受 2 个真实 ICP 回环并完成 1351 状态 PGO；相对 v2 最大位移 25 mm。由于输入和参考同源，自参考 ATE 15.91 mm 不是精度提升；PGO 后全量重去畸变和长序列独立评价仍缺失。
- **阶段五**：r332 的 440,085 点/347,564 有色点全部具备一致的 selected camera/stamp/UV/depth 溯源；r335 生成带色 mesh/surfels。旧 r272 无逐点 view ID，不能补造。表面仅是派生结果，不替代无降采样源 PCD。
- **阶段六**：Bright 两次独立读包的 6 个位姿逐值一致；只有兼容性/重复性意义。最终 CTest **12/12 通过**。r164/r271/r272 关键 SHA-256 均未变化，见 `retail/evaluation/r338_critical_assets_sha256.json`。未删除实验、未提交 git、未重跑全段着色。
- **解除阻塞所需最小证据**：① 正确外参下，共同 holdout、跨窗口、重复运行和独立几何指标一致改善；② 光度/外参/时间优化通过独立 holdout 与可观测性门禁；③ 更多经过几何验证的回环及 PGO 后全量重去畸变/一致性评价；④ 多数据集、多轮重复及真正独立参考；⑤ 完整交付哈希、PCD 源键/溯源和表面质量报告。当前不得宣称优于既有 LIO/v2 或达到生产级精度。

## Review R3 Update — r339–r357 全段工程闭环与 NTU 独立参考负结果

- **Result**: `blocked`。工程证据进一步补全，但真实精度与全局一致性仍未通过；不得将“所有可执行阶段已推进”写成“六阶段验收完成”。
- **PGO 全段重去畸变**：r340 输出 initial/optimized 各 29,400,720 点，完整 136 s bag、未着色；source/位移/覆盖全量审计结果以 run 内 `r346_full_row_audit.json` 为准。r339 只是 20 s 误标截断，已显式标记。r340 与 r272 总点数差 8,064，不能宣称跨版本 source 集合完全一致。
- **回环泛化**：r343 证明两条训练 ICP 边在 PGO 后残差接近零；r344 leave-one-loop-out 中，未参与优化的一边仍有约 2.8–3.1 cm、0.41–0.43° 误差，无实质改善。只有两条局部边且缺少独立轨迹/几何真值，不能声称全局回环精度提升。
- **合成链**：r345 三档均通过 truth TUM + source-exact 无降采样 PCD 端到端审计；这只验证管线和可观测合成子集，不是真实数据验收。
- **NTU 独立 Leica**：修复相对窗口 origin 的跨 topic 错误后，r350 确认位于 60–68 s。72 个共同 GT 关联样本上，initial/optimized 独立 SE3 对齐 RMSE 分别为 **5.595/9.068 cm（LVI）**、**5.595/12.394 cm（visual-only）**、**5.595/5.927 cm（LiDAR-only）**；共用 initial 对齐时 LVI 为 **13.332 cm**。stride=1 与 `lidar_offset_s=-0.1` 消融也未转正。GT 独立于传感器，但初值是同次 Super-LIO，且使用局部 SE3 对齐，因此不是 origin-independent/E-from-scratch ATE。
- **新发现的实现口径**：`plane_neighbors` 从未生效，实际仅单 voxel；`point_stride=2` 曾硬编码。r357 起实际参数写入诊断，`lidar_point_stride` 可配置，旧 `plane_neighbors` 明确标为 ignored。窗口起点和绝对时间也写入 manifest/run_context，并有首帧一致性断言。
- **仍需解除阻塞**：视觉跨帧尺度/深度、时间与相机–IMU/LiDAR–IMU 外参需要独立 holdout 和可观测性验证；需要更多真正独立轨迹/姿态/几何参考、更多回环及跨窗口重复。eee_01 仍缺同次初值；RTK 仅 16 个控制点且需 ENU/base 转换和 compressed-image 支持，不能替代 dense ATE。
- **PCD 合同**：所有本轮 NTU 窗口均保留 1,310,720 行及 source key，轨迹覆盖 100%，无体素/空间去重；r340 全段审计不改写、不采样交付 PCD。未删除旧实验、未覆盖 r164/r271/r272、未重跑全段着色。
- **最终跨窗口补充**：r362 的 60–68、80–88、100–108 s 三窗口 Leica independent RMSE 全部恶化（增量 +3.47/+1.25/+2.20 cm），60–68 s 重复逐值一致。固定位姿 r359 仅使 holdout 从 8.181 降至 8.144 px，说明联合优化主要靠移动位姿吸收不一致。r363 IMU 预积分 8/8 区间可积但优化发散至约 80 m paired RMSE，已标禁止采用，原始 IMU 单位正常。
- **最终工程状态**：Release 构建及 CTest 12/12 通过；GetDiagnostics 为 0。r340 全量 29,400,720 点 source exact、全有限、覆盖 100%，位移中位 11.59 mm/P95 29.22 mm/max 310.81 mm。r358 资产哈希和非破坏性归档清单已生成；没有删除文件或提交 Git。

## Review R3 Update — r365–r366 在线深度先验接线与最终状态

- **Result**: `blocked`。本轮关闭的是“在线深度开关无真实关联”的工程缺口，不是精度验收。
- **实现有效性**：fresh bag 现在从本次源扫描、初始逐点轨迹和训练关键帧生成深度先验；holdout 不参与、地标坐标不移动、拒绝原因逐地标可追溯。冻结重放只使用快照内已有先验。新增 4 个关联测试和 1 个优化器因子接线测试，最终 Release **CTest 13/13 通过**、诊断 0。
- **真实门禁**：r365 实际有 **385 个深度残差**，排除了“0 因子”假启用；但共同 holdout RMSE 相对 r350 **4.3973→4.5303 px**，Leica independent **9.0675→11.2367 cm**，求解未收敛。相对 initial 5.5951 cm 也明显恶化，因此不采用、不扫参、不回写标定。PCD 仍为 1,310,720 行 source exact、覆盖 100%。
- **资产边界**：r366 已重算并确认 r164/r271/r272 SHA-256 不变，15 项最终证据存在；未删除/移动实验，未提交 Git，未重跑全段着色。
- **结论不变**：六阶段中的可执行工程项已有大量实现和负结果证据，但 AC-6 稳定真实改善、独立时间/外参 holdout、IMU 可用初始化、更多回环泛化、多数据集独立参考及表面/地图独立质量验收仍未满足。不能声称“所有阶段验收完成”或“达到高精度生产可用”。

## Review R3 Update — r367–r370 第二序列与 RTK 离散参考

- **Result**: `blocked`，且新增证据进一步否定“当前 BA 修正可直接采用”。这不是“未运行数据集”的缺失，而是已运行后未通过门禁。
- **NTU eee_01**：从同次 Super-LIO 新生成初值（非 GT），r369 正常收敛并输出 1,212,576 个完整源点；68 对 Leica 样本的 independent RMSE **5.5989→6.3942 cm**、shared 7.5386 cm。holdout RMSE 3.4307→3.4861 px，且有 263 次查询失败，因此只能报告有效子集。
- **RTK seq2**：官方外参/杆臂/坐标路径经 Super-LIO 全 16 点回归核验；r368 LiDAR-only 窗口保留 8,932,896 个源点。14 个窗口外控制点完全未变，不能计入改善；仅 MS0010/MS0011 有轨迹修正，两点 RMSE **0.448019→0.448579 m**，均轻微恶化。16 点是离散参考而非 dense ATE，未用于 SE3 拟合。
- **可复现性**：新增 RTK 评价器及时间排序/杆臂/坐标变化测试，最终 **14/14 CTest 通过**。`r370_cross_dataset_summary.json` 明确列出各序列/窗口初值、优化、shared、holdout、求解和 PCD 字段。
- **阶段判定**：AC-14 的“至少一个真实窗口”早已满足，现还增加第二 NTU 序列与 RTK LiDAR-only；但 AC-6/AC-7 的真实稳定改善仍失败。压缩图像解码、连续时间偏移精化、可用 IMU 初始化、独立外参 holdout、更多回环与表面独立评价仍未闭环，不能标记六阶段全部通过。

## Review R3 Update — r371–r374 可复现性收尾

- **AC-2 工程证据通过**：Bright 全 bag **667/667 scans** 两次读取的四个核心审计文件逐字节一致；早期 15/200 帧报告已明确降格为窗口证据，不能误称全量。
- **AC-13 工程证据补齐**：新 run manifest 保存 argv、实际配置/标定/输入快照与哈希、可执行文件 SHA-256、Git HEAD/branch 和限定范围状态；新增 `validity.json`。历史 run 不回写。FR-7 增加小窗口位姿协方差状态，固定/跳过/秩亏均显式标记，不能把它当独立精度。
- **最终验证**：Release CTest **15/15**、GetDiagnostics 0。上述工作不解除 R3 `blocked`，因为真实独立精度、IMU、时间/外参 holdout、回环泛化和表面质量门禁仍未通过。

## Review R3 Update — r376–r380 LiDAR Huber 单位修复与受控消融

- **Result**: `blocked`。本轮修复了真实的鲁棒核单位 bug 并补齐受控消融/PCD 审计，但所有 tested NTU 独立 Leica RMSE 仍差于初值，R3 未解除。
- **Huber 单位修复**：`local_bundle_adjuster.cpp` 与 `calibration_refiner.cpp` 原先把按 `sigma` 归一化后的 LiDAR 残差直接配 `HuberLoss(0.05)`，等价约毫米级阈值，严重削弱 LiDAR 约束；现改为 per-observation `delta = huber_lidar_sigma / sigma_eff`（米制残差单位），写入 run_context 语义并新增 `LidarHuberDeltaUsesMetricResidualUnits` 回归测试。
- **r376 → r377（LVI+IMU，IMU scale=1.0）**：r377 独立 Leica **5.5951→6.3637 cm**（r376 为 10.012 cm），训练/留出重投影 **0.738→0.840 px / 4.128→4.655 px**；仍差于初值 5.5951 cm，LiDAR 平均点面残差初始→优化 **0.01897→0.03522 m** 恶化。修复有效但不足。
- **r378（LiDAR-only，新 Huber）**：收敛 5 次，cost **40.3367→37.7344**，889 LiDAR、0 visual/IMU；平均点面残差 **0.01897→0.018217 m** 下降，但独立 Leica **5.5951→5.7959 cm**（+0.2008 cm），shared **5.8103 cm**。全量 PCD **1,310,720** 点全部有限、source exact、轨迹覆盖 100%。证明局部点面残差下降不等价于独立轨迹改善。
- **r379（LiDAR+IMU，新 Huber）**：收敛 7 次，cost **528.1867→191.7063**，889 LiDAR + 8 IMU 区间全部成功，保存 `ntu/frozen/r379_frozen_ba`；平均点面残差 **0.01897→0.02261 m** 恶化，独立 Leica **5.5951→6.1299 cm**（+0.5348 cm），shared **6.5914 cm**；PCD 1,310,720 全有限/source exact/覆盖 100%，`validity.json` 正常写出且 `accuracy_acceptance_passed=false`。
- **r377 诊断**：全局相机时间偏移拟合约 +0.07 ms 可忽略；训练残差存在逐 KF 竖直偏置但半径/深度/视角分箱无显著畸变主导；初始→优化位姿变化均值约 6.6 cm（z≈-3.3 cm），Sim(3) 拟合约 0.86% 尺度收缩与约 4.07° 旋转，残余形状漂移约 3.48 cm，提示视觉 BA 存在尺度/形状拉偏而 LiDAR 约束不足。
- **结构限制**：`buildBaInput` 使用初始位姿与初始 dense 轨迹构建并冻结世界系局部平面地图与 `p_i_reference`；当前 LiDAR BA 实质向冻结初值地图配准，r378 说明其局部残差改善不能纠正独立轨迹误差。要解除 R3 需改变该冻结结构/增加真正独立约束并以独立参考验证，而不是采用当前修正或事后调参。
- **工程修复与验证**：修复 `e_mapping.cpp` 写 validity 时对 `reprojection_metrics.json` 中 null/missing `optimized` 的访问（`--no-visual` 原在输出完成后抛 `json.exception.type_error.305` 并返回非零）；r379 正常退出。Release 重建后 **CTest 15/15** 通过。证据：`ntu/evaluation/r380_ntu_huberfix_ablation_summary.json`、`retail/evaluation/r380_final_evidence_sha256.json`（43 项，0 缺失，旧交付哈希未变）、`retail/evaluation/r380_non_destructive_inventory.json`（r376–r379 新资产约 347.9 MB）。

## Review R3 Update — r381–r423 连续时间 LiDAR 改进、视觉输入不一致与 IMU 初始化修复

- **Result**: `blocked`，但出现首个跨多窗口的小幅正向 LiDAR 信号；尚不能宣称精度通过、稳定泛化或默认采用。汇总 `ntu/evaluation/r423_r381_r423_evidence_summary.json`（18 组）与 `r395_continuous_lidar_multi_window_summary.json`（6 组），证据清单 `retail/evaluation/r423_final_evidence_sha256.json`（62 项，旧交付哈希未变）。
- **已证实的模型不一致**：LiDAR 点面因子把扫描分配给最近 KF，并用该 KF 单一位姿修正全部点；最终 dense 轨迹却按点时刻插值相邻 KF 修正。r379 的 889 点 dt 中位 **0.246 s**、最大 **0.540 s**，两种预测点位置差 mean **5.96 mm**、P95 **26.8 mm**、max **58.9 mm**。新增默认关闭的 `continuous_lidar_correction` / `--continuous-lidar`，按点时刻对相邻 KF 的 world-left 修正做线性混合；端点严格退化为原因子，不是完整 SE3 样条。新增 `ContinuousLidarPlaneFactor` 端点/插值与双 KF 优化回归，CTest **15/15**。
- **正向结果**：同一 r379 冻结集、同一评价窗口，最近 KF r386 为 **5.7959 cm**，连续 r382 为 **5.5393 cm**。eee_03 的 40–48/60–68/80–88/100–108/120–128 与 eee_01 60–68 共六组，初值→连续 LiDAR-only independent RMSE 全部下降，平均约 **−2.75 mm**，shared-initial 也全部下降；r382/r390 四条轨迹 SHA-256 完全一致。PCD 均全量 source exact、轨迹覆盖 100%，点数分别为 1,327,104/1,310,720/1,310,720/1,294,336/1,212,576 等。
- **不能解除阻塞的反证**：scan 奇偶训练留出中，even 改善至 **4.920 cm**，odd 恶化至 **7.644 cm**；地图重关联第 2 轮 **5.510 cm**、第 3 轮恶化至 **5.754 cm**（累计 shared 5.852 cm）；官方 NTU `lidar_offset=-0.1` 与连续因子组合为 **5.766 cm**（初值 5.474 cm）。因此不默认开启、不继续迭代自建地图、不采用 −0.1 s。
- **视觉根因证据**：60–68/80–88/100–108 的连续 LVI 分别恶化至 **7.481/6.800/5.249 cm**。min-train=3/4、freeze-landmarks、`--min-visual-kf-obs 30` 均未解决（7.297/6.857/7.169 cm 等），纯视觉为 **12.394 cm**。新增 per-KF 诊断：60–68 后段 KF6/7/8 仅 13/13/9 个 accepted 训练观测，三角化拒绝 **517/531/435** 个观测，reference-error 拒绝为 0；每 KF 实际约 600 tracks，不是缺图/KLT 断开。独立 DLT 初值误差 KF0–1 中位 **0.95 px**、KF5–6 **2.93 px**，KF6–7 **357/401** 个负深度，KF7–8 中位 **6.52 px**。这支持“初始轨迹与图像几何在部分路段不一致”，而非单纯 landmark 自由度或 BA 权重；尚不能唯一区分时间、姿态和标定误差。
- **IMU 修复与结果**：运动段 0.5 s 比力均值曾被用于重力对齐（r379 水平分量约 0.156 m/s²）；现增加加速度/角速度 std 与比力模长门控，非静止时回退 `(0,0,-9.81)`。同时修复 `--no-visual` 时首速度固定为 0，现 fresh/frozen 都由 KF 轨迹差分初始化。r419 仍为 **6.253 cm**，IMU 继续禁用；这不等于预积分、噪声和零偏已验收。
- **其他修复**：fresh-bag 的 `--min-train-observations` 原来只在 frozen replay 生效，r391/r392 是无效对照；现已在共同路径过滤并记录排除数量，r393/r394 实际 visual residuals 从 1585 降至 963/288。`evaluate_ntu_prism.py` 增加 frozen replay 所需的显式 `--t0/--t1`，默认 fresh-run 行为不变。
- **r424–r427 追加**：全段约 0.5 s 区间 IMU 相对旋转扫描显示宽缓时间最优区（约 −0.05…−0.08 s），且不同 20 s 时间段不一致，不能据此认定固定时钟偏移，未改配置。scan 留出漂移集中在低覆盖后段 KF：新增 `--min-lidar-kf-obs`，将低于计数阈值的 KF pose 直接固定（不删除因子观测或 PCD）。阈值 25 时 even/odd 为 **5.441/6.884 cm**；阈值 30 固定 even KF7/8、odd KF0/5/7/8 后为 **5.363/5.800 cm**（shared 5.369/5.865）。odd 仍差于初值 5.595 cm，因此覆盖门禁只抑制部分不稳定，**未通过 scan 留出泛化**，不默认启用。
- **下一步解除 R3 的必要条件**：独立于 Leica 选择的相机/LiDAR/IMU 时间与外参核验（需跨窗口一致证据）、真正未见扫描泛化、视觉三角化失败段的输入修复，以及 IMU 预积分/零偏独立验证。当前不得宣称六阶段精度验收通过、稳定超越初值或达到生产可用。

## Review R3 Update — r429–r451 严格扫描隔离、时间敏感性与边界正则

- **Result**: `blocked`。本轮没有得到可替代官方零偏移协议的稳定精度验收；但补齐了严格未见扫描、真实连续残差诊断和固定时间敏感性分析，不能再用“观测数不足”或“评价器时间列错误”简单解释全部失败。
- **实现与测试**：新增默认关闭的 `plane_neighborhood_voxels`、多体素 KNN `plane_neighbors` 和独立 `plane_min_range_m`；修正 `po.voxel_size` 未显式传递。`lidar_train_scan_parity=0/1` 时参考地图只含训练扫描， held-out 扫描保留为 `train=false` 评价，不参与平面构建或 Ceres。连续诊断按真实时间 bracket 输出 mean-abs/RMS 和 scan parity。新增 `test_local_plane_map.cpp`、`test_ntu_prism.py`，最终 **CTest 17/17**、Diagnostics 0。r447/r382 四条 KF/dense TUM SHA-256 完全一致。
- **LiDAR 结果**：全 27 邻域无 KNN 的 r430 达 115,020 残差，但跨表面混合导致末段大漂移和 8.185 cm，已否定。KNN20 的 r433 两组训练/未见扫描残差均略降；零偏移 Leica 为 5.735/5.921 cm，仍未通过。20 s/21 KF r434 为 6.415→6.607 cm。末 KF 固定与 0.10/0.02 m 初值先验只能抑制漂移，−0.08 s 下分别约 3.434/3.436/3.470 cm，不优于无先验 3.428 cm，均不默认采用。
- **时间证据**：六窗口 IMU 旋转扫描一致为负偏移（中位约 −0.08 s），全段 Leica 曲线也在 −0.13 s 附近最低；但官方 NTU 教程/viral_eval 没有额外时移，论文只报告时间同步误差界。`--gt-time-shift-s` 默认 0，非零结果明确为非官方敏感性。固定 −0.08 s 只改 GT 查询时，六组连续 LiDAR 的 independent/shared RMSE 全部改善；这不能冒充官方 ATE，也不能证明时钟物理归属。r439/r440 整体移动时间戳、r448/r449 姿态滞后/提前改写均未得到同样稳定的 BA 改善，因此没有回写时间标定。
- **视觉/IMU 反证**：Essential 时间最优随图像对变化，前半段手眼修正对后半段泛化有限；`image_offset_s=+0.10` 在 60–68/80–88 分别恶化至 6.454/7.569 cm，且 80–88 留出重投影变差。固定 −0.08 s 后 LVI 三窗口仍为 6.106/4.026/4.739 cm，纯视觉 11.632 cm，IMU 4.173 cm。继续禁用。
- **PCD**：r450 对 12 个 fresh run 全量审计通过，1,212,560–1,327,104 点，source order/ID/timestamp exact、轨迹覆盖 100%、无体素/空间去重/删除点。r442/r447 是冻结数值回放，没有新原始 PCD，不纳入重建通过数。
- **下一步**：若继续解除 R3，优先核实 NTU Leica/onboard 时间同步的物理证据并预先锁定评价协议；在未改协议的前提下，需要跨窗口重复、严格未见扫描 Leica 配对改善和可复现默认候选。不得因 −0.08 s 敏感性结果宣称“已达 3 cm”“独立 ATE 通过”或超越 FAST-LIVO2。

### r453–r456 追加：时基校正后的先验复验仍不稳定

- 在整体时间戳 −0.08 s 的同一 TUM 上，r439 原无先验优化出现末 KF 16.8 cm 漂移；末 KF 固定/0.10 m/0.02 m 先验分别为 4.300/3.771/3.493 cm。新增默认关闭的 `initial_pose_prior_sigma_m` 与 CLI，冻结序列化和配置回归通过，CTest 17/17。
- 固定 0.02 m、不逐窗调参，六窗结果 4 优 2 劣，平均 independent 增量 −0.0091 cm、shared −0.0003 cm；40–48 与 80–88 仍恶化。故先验只限制漂移，不证明精度改善，不默认启用。六窗 PCD 全部通过全量 source/覆盖/零降采样审计。
- 源码核查未支持“TUM 一律错标 scan-start”的简单解释：Super-LIO `GetNavState()` 使用 `current_time_`，`Propagation_Undistort` 将观测时间设为 `lidar.end_time`。−0.08 s 仍只能作为经验证的敏感性偏移，不能写成已确认硬件时钟误差。**R3 继续 blocked。**

### r458 归档检查点

- 仅更新交付状态与选择性 Git 归档范围，没有新的算法或精度结论。提交范围限定为 `solution_e_high_precision_mapping/` 的可复现源码/配置/脚本/测试、本规格目录和 `debug-lidar-ba-drift.md`；不包含其他方案改动、构建产物、备份源码或子模块指针。
- r457 清单是历史时刻证据，不回写其中的文档哈希。当前结论仍为：**CTest 17/17、默认数值路径确定性通过、近期 fresh PCD 合同通过，但官方 NTU Leica 独立精度与跨窗口泛化未通过，R3 blocked。**
- 后续清理只释放未被证据清单或明确交付保护的旧 PCD/日志空间；保留目录、结构化结果、轨迹、provenance、冻结输入和受保护交付。释放空间后继续追查 Super-LIO TUM 的真实时间来源，不以 −0.08 s 非官方敏感性结果替代正式验收。

### r459–r470 原点修正、时间反证、五窗 BA 负结果与实际清理

- **Result**: `blocked`。r465 的初始轨迹数值改善不能转化为 BA 后精度通过；r463/r466/r467 在两种时间口径下均只有 1/5 窗口改善，不能默认启用原点假设或连续 LiDAR 修正。
- **原点证据的边界**：off_r1 TUM 与 B-Lite 同哈希，现存 Super-LIO 配置未开启 `lio.extrinsic.apply_lidar_imu`，当前代码在此开关关闭时不把原始点变换至 IMU，因此支持 `T_wi=T_wl*T_il^-1` 的解释。r477 已找到完整历史 run 及配置/哈希，但未找到与 `6283fdcd…` 完全匹配的源码或二进制，不能把它写成对当时实现的完全追溯；eee01 r367 也不能直接套用。r469 确认 dense TUM 写出保持 IMU 原点，`*_lidar.tum` 才是 LiDAR 原点，不存在写出时自动逆转造成的二次转换。
- **时间与评价**：原始 IMU 角速率相关不支持 80 ms 传感器间固定偏移；−0.08 s 仅是固定 GT 查询敏感性。官方评价器的零偏移、SE3、括号关联和杆臂公式已复核。全段自由时移/杆臂拟合属于 Leica 参与的诊断，不能作为独立标定。
- **PCD 与清理**：r470 按保护清单删除 330 个未受保护旧 PCD 和 231 个普通日志，释放约 20.35 GiB；r457 全部 35 项资产与 r164/r271/r272 存在。删除的是可重跑 payload，不是结构化数值证据；但对应历史 PCD 已不能直接复查，需要重跑恢复。r463/r466 新 PCD 已在 r472 完成全量 source-order 审计并通过。
- **下一步**：优先做实际位姿/实际 `q_a0/q_b0` 下连续因子残差和有限差分、cost 与写出轨迹一致性、参考地图自包含/坐标约定核查，以及单 KF 与连续 blend 的隔离实验。不得再用 Leica 逐窗选择时移、杆臂、先验或权重；任何候选必须在预先固定的五窗、严格 unseen scan parity、双时间口径和 independent/shared 指标下复验，并完成全量 PCD 审计。

### r471–r481 PCD 合同、最近 KF 对照与时间/杆臂排除

- **PCD**：r472 对 r463/r466 五组完成全量审计，共 6,557,056 行；source order 和 `scan_id/point_id/timestamp` 逐行一致，XYZ 全有限，轨迹覆盖 100%，零降采样、零空间去重、审计未删点。r471 同时记录清理副作用：168 份历史 JSON 的 630 个路径字符串指向已删 PCD；保留的是数值报告，不是仍可打开的 payload。
- **BA**：r473 最近 KF 模型在 60–68 同样恶化，且幅度大于 continuous。冻结输入的初始 cost、optimized TUM 的最终 cost 均由独立计算复现，说明 Ceres 与写盘一致，不能再用“优化结果没有写出”解释。world-left parameterization 和自动微分残差未发现符号反转；dense 修正与 KF 一致，shared 对齐也恶化。
- **时间**：r477 证明正常 scan 的 TUM 位于 header 后约 97 ms，符合 scan-end，而非 header 前的一帧错位。r476 的负 IMU 时移在 r478 加入转角尺度后不再有唯一解释：LIO 相对转角幅值仅为陀螺积分的约 0.85–0.94，负偏移会被幅值缩小污染。原始 IMU 同步和输出状态时间必须继续分开讨论；当前没有依据把 −0.08 s 写成硬件标定。
- **杆臂**：官方 `trans_B2prism.csv` 与代码中的 `[-0.293656,-0.012288,-0.273095]` 完全一致。r481 在固定 SE3 对齐后逐窗拟合杆臂增量均近零，不支持继续通过改棱镜向量消除系统误差。
- **验证边界**：当前源码未改，正确 ROS 环境下 CTest 17/17。尝试用旧 B-Lite 可执行文件链接当前 `liblio.so` 做短回放失败，未产生有效新轨迹；因此没有把该失败用于时间或精度结论。
- **Decision**：R3 仍 `blocked`。后续若继续算法修复，应围绕“为什么低平面残差的修正方向不改善独立轨迹”设计结构实验，而不是继续扫时间、杆臂、先验或权重；任何新候选仍须预先固定五窗和留出规则。

### r483–r488 严格 parity 负结果、平面质量与评价/外参排除

- **严格扫描 parity**：r484 在 60–68、最近 KF、无视觉、原点转换和相同 9 KF/30 次迭代下分别只训练 parity0/1。Ceres LiDAR residual 为 **244/189**，cost **11.4619→8.6791**、**8.0431→5.5902**；独立 Leica 分别恶化到 **8.5986/8.3280 cm（零偏移）**和 **5.3701/6.5864 cm（−0.08 s）**，shared 为 **8.9487/9.5492 cm** 与 **5.9958/8.1784 cm**。r485 对 r473 和两组 parity 的 6 份 PCD 全部通过 source-order/source-key、有限 XYZ、轨迹覆盖和零删除审计，每份 **1,310,720** 点；但 parity0/1 平均点位移约 **0.116/0.123 m**，最大约 **6.65/3.18 m**。严格留出没有救回精度，不能采用该路线。
- **平面质量**：r487 从 r473 全量 initial PCD 重建查询体素并排除当前 `scan_id`，1,016 条观测的法向与冻结记录最大差 **9.35e-6**、质心最大差 **4.31e-7 m**，证明冻结平面与 initial 点云一致。曲率范围约 **1.12e-6–2.38e-2**，全部低于默认 0.08；曲率与初始绝对点面残差相关系数仅 **−0.014**。因此当前证据不支持“大量墙角混合面导致 BA 恶化”，但不排除地图冻结、跨扫描偏置或错误运动归属。
- **评价复核**：r488 使用 SciPy `Rotation.align_vectors` 和官方 GT 关联独立复算 r473，initial/optimized/shared RMSE 为 **6.386302/6.599429/6.617735 cm**，与报告差 <`2e-15`；Leica 计算不是矛盾来源。
- **外参方向**：E `loadCalibration` 将 `extrinsic_R/T` 直接构成 `T_il`（LiDAR→IMU），Super-LIO 的 `apply_lidar_imu=true` 路径也按 `p_imu=R_LI*p_lidar+t_LI` 使用。FAST-LIVO2 `LIVMapper.cpp:361–401` 传入同一 `extrinsic_R/T`，而 `vio.cpp:207–211` 在 `setImuToLidarExtrinsic` 内转成 `Rli=R^T, Pli=-R^T t`；这是 setter 内部的 IMU→LiDAR 表示，不要求 E 再求逆。r347 的 R=I、t=`[-0.050,0,0.055]`。未发现新的双倍/反向杆臂错误，也未据此修改任何外参或重跑 Leica 调参。
- **无效回放**：r483 最后一次旧 B-Lite 回放仅产生 `undefined symbol: currentLidarInformationEv`，没有有效轨迹；与此前失败一样不得用于时间、外参或精度结论。
- **Decision**：R3 仍 `blocked`，本轮无 C++ 改动。停止无新结构假设的 parity/权重/时间/杆臂扫描；下一步应量化逐扫描/逐 KF 残差贡献和参考地图的跨扫描系统偏差，检验“向冻结自建地图配准”的模型偏差。任何候选仍须使用预声明五窗、双时间口径、independent/shared 对齐及全量 PCD 审计。

### r489–r510 参考独立性、求解器、旋转自由度与上下文对照

- **同 KF 自参考**：r489 用扫描首点时间和 9 个 KF 时间重新归属参考点，原 r473 平面中同 KF 点平均占 **32.0%**，35 条观测几乎全来自同 KF；排除同 KF 后 569/1,016 条不足 12 点。r491 实现默认关闭的 `plane_exclude_same_kf_references`，有效 LiDAR residual **709**、cost **32.6377→29.1183**；60–68 零偏移 **6.3863→6.3830 cm independent / 6.4617 shared**，`−0.08 s` **2.4485→2.5740 / 2.7705 cm**。不是稳定修复。
- **修正方向与可观性**：r492/r499 显示 KF2/KF7 在 shared GT 下误差增加，BA 平移修正与 Leica 所需方向可相反；法向信息最弱特征值显著低于最强值。r496 未发现单一距离/入射角或高残差组主导。r495 重复平面的法向距离端点变化中位约 **+0.18 mm**、95% 分位约 **+2.90 mm**，没有观测到支持“同一平面随时间大幅单调漂移”的证据。
- **求解器/A-A**：r502 用独立 SciPy 目标函数及解析梯度逐 KF 复现 Ceres 代价与位姿，总 initial/final cost 为 **46.5378619163/43.3401463193**；KF7 的 BFGS 数值差异约 `2.4e-5` cost，其余一致。结合既有自动微分/因子有限差分测试，未发现求解器或导数实现异常。r506 默认路径 frozen replay 的 initial/final cost 与四条 KF/dense TUM 均和 r473 逐字节一致。r501 发现 dense 插值写回与最近 KF 因子的最终点面残差 RMS 差约 **0.285 cm**，但量级不足以解释 Leica 恶化。
- **固定旋转**：r506 新增 `lidar_translation_only`（纯几何实验，禁止与 IMU/视觉/光度/深度因子同开），cost **46.5379→45.3552**；零偏移 **6.5828/6.6180 cm**，`−0.08 s` **2.6870/2.7751 cm**，均未改善。
- **扩展上下文**：r507 读取 58–70 s、仍优化/评价原 60–68 s 的 9 KF，residual **1267**，cost **54.2470→51.6715**；零偏移 **6.2159/6.2240 cm**，`−0.08 s` **2.3931/2.4167 cm**。r508 用 `lidar_train_only_keyframe_span=true` 让 60–68 s 外 scans 只参与参考地图，训练 residual **1052**、cost **46.2111→43.6267**；零偏移 **6.3047/6.3101 cm**，`−0.08 s` **2.4572/2.4729 cm**。r507 的单窗约 1.7 mm 改善未经五窗/重复性验证，不能据此采用；r508 在敏感性口径反而略差。
- **独立参考 parity**：r509 新增 `lidar_reference_scan_parity`。train0/ref1 residual **245**、cost **8.6660→6.8365**，零偏移 **8.8756/8.9511 cm**、`−0.08 s` **5.6661/5.7810 cm**；train1/ref0 residual **312**、cost **11.9472→9.4359**，零偏移 **7.7238/8.8959 cm**、`−0.08 s` **5.2768/6.9439 cm**。即使查询不参与参考，仍严重恶化。
- **PCD/测试**：r497 与 r510 审计 r491、r507、r508、r509 共 5 个 fresh run；r491/r509 每份 **1,310,720** 点，r507/r508 每份 **1,966,080** 点，全部 source order/key 一致、XYZ 有限、轨迹覆盖 100%、`voxel_downsample=0`、`spatial_dedup=false`、删除 0 点。r506 是冻结数值回放，不产生新原始 PCD。最终 Release **CTest 17/17**；新增参数化、calibration 和 frozen round-trip 覆盖。
- **Decision**：R3 仍 `blocked`，所有新开关默认 false。证据不支持继续通过 parity、固定旋转、扩大邻域/上下文或权重扫参宣称修复；下一步若继续，应引入独立于当前 LIO 自建地图的几何约束或可验证的相对运动/IMU 模型，并先在预声明窗口做非 Leica 残差与跨窗口检验。

### r512–r515 当前 IMU 复验与五窗扩展上下文

- **r512 IMU**：直接复用 r473 的同一冻结 LiDAR 观测、初始速度差分和默认 IMU 噪声，只打开 `use_imu`；实际 **1016 LiDAR + 8 IMU residual**，迭代 10 次，cost **403.87248→105.88769**。零偏移 optimized independent/shared 为 **6.0369/6.1465 cm**（initial 6.3863），`−0.08 s` 为 **2.6856/2.9381 cm**（initial 2.4485）。这是混合且依赖时间口径的结果，不能宣称 IMU 修复或采用；仍未完成零偏/预积分独立验收。冻结数值回放不产生新 PCD。
- **r513/r514 预声明五窗**：为避免 r466 continuous 与 r473 nearest 混用，40/80/100/120 各补跑 8 s nearest 基线及前后各 2 s、共 12 s 上下文；KF 时间直接取对应原 8 s 轨迹，60/68 复用 r473/r507。评价仍是原五窗，零偏移与固定 `−0.08 s` 分开，报告 `r514_nearest_context_five_window_summary.json`。
- **相对同因子 nearest 基线**：context−base 的 optimized independent RMSE（mm，零偏移/−0.08 s）为 40 **−0.565/−0.441**、60 **−3.835/−2.937**、80 **−1.499/−1.232**、100 **−1.088/−0.012**、120 **+0.838/+1.598**。扩展上下文在多数窗口降低了相对本组基线的误差，但 120–128 反向。
- **相对原始 Super-LIO 初值**：nearest 基线五窗全部恶化，零偏移/−0.08 s 平均增量 **+1.247/+1.158 mm**。context 的零偏移增量为 **+0.493/−1.704/+0.332/−0.945/+1.909 mm**，平均 **+0.017 mm**、2/5 改善；`−0.08 s` 为 **+0.644/−0.553/+0.168/+0.198/+2.311 mm**，平均 **+0.553 mm**、1/5 改善。shared-initial 也没有跨窗稳定收益。因此 r507 的单窗约 1.7 mm 不是可泛化修复，不更改默认上下文。
- **r515 PCD**：r513/r514 的 8 个 fresh run 均保留全量源点；40/80/100/120 基线分别 **1,327,104 / 1,310,720 / 1,310,720 / 1,294,336**，context 均 **1,966,080**。initial/optimized 的 source order、`scan_id/point_id/timestamp` 全部一致，XYZ 有限、轨迹覆盖 100%，`voxel_downsample=0`、`rgb_voxel_size=0`、`spatial_dedup=false`、审计删除 0。汇总 `r515_five_window_pcd_audit_summary.json`。
- **Decision**：R3 仍 `blocked`。不再按窗口选择上下文或扫正则；独立参考轨迹/地图是下一结构方向，任何来自其他算法的初值都必须单独记录原点、时间和算法来源，不得与 Super-LIO 初始评价混为同一基线。

### r516–r520 FAST-LIVO2 独立参考轨迹/地图实验

- **独立轨迹来源**：使用本地 `third_party/FAST-LIVO2-ROS2` 的 `fastlivo_mapping`，`img_en=0`、IMU/LiDAR 开启，沿用官方 NTU 外参和 `lidar_time_offset=-0.1`。首次因缺少强制相机标定中止，未产生轨迹；补入 `camera_NTU_VIRAL.yaml` 后完整播放并保存 **1,810** 个位姿。轨迹归档于 `ntu/reference/r516_fl2_lio_only_run/fl2_imu_origin.txt`；输出按 FL2 IMU/body origin 处理，没有套用 Super-LIO LiDAR-origin 转换。
- **仅作诊断的轨迹评价**：FL2 自身零偏移 Leica 局部 paired scale-1 SE3 RMSE：40/60/80/100/120 = **1.5632/1.8579/1.5820/1.8615/2.0045 cm**；固定 `−0.08 s` 敏感性 = **2.0556/4.6946/2.5495/2.8313/2.4545 cm**。这些数字不是 E 的精度、不是 origin-independent ATE，也不能与 Super-LIO 的 `−0.08 s` 口径混用。
- **接口语义**：新增 `--reference-trajectory PATH` 与 `--reference-tum-lidar-origin`。参考 TUM 只用于 `LocalPlaneMap` 的参考点世界坐标；query 点运动、KF 状态、优化变量和输出写回仍使用原 Super-LIO 轨迹。对齐只用所选 9 个 KF 的同时间位置，固定 scale=1，不用姿态或 Leica，并变换整条参考轨迹。该模式禁止与 visual/IMU/photometric/metric-depth 因子同开；缺任一 KF 覆盖即失败。默认不传参数时行为不变。新增测试覆盖已知 SE3 恢复、query 不变、非 KF 状态变换和缺失覆盖；最终 **17/17 CTest**。
- **对齐可行性**：Leica-free 窗口 KF 对齐拟合 RMSE 为 40/60/80/100/120 = **3.763/6.923/4.210/3.850/3.766 cm**，第三奇异值很小；全序列对齐后局部轨迹差约 8–16 cm。说明两条轨迹不仅有整体刚体差别，还有明显局部形变和弱 yaw 可观性。
- **r518 不做时间补偿**：60–68 的 9 个 KF 与 r473 完全一致，alignment fit RMSE **6.9153 cm**、max **15.7892 cm**；有效 LiDAR residual 从 1016 降至 **405**，cost **45.6465→21.6012**。零偏移 optimized independent/shared **5.8273/6.0553 cm**（initial 6.3863），`−0.08 s` **4.0726/4.3901 cm**（initial 2.4485）。零偏移改善与时间敏感性恶化并存，且关联数显著减少，不能视为可靠修复。
- **r519/r520 单一全局时移**：全序列角速度模长匹配的最优 grid `delta=−0.0275 s`、抛物线细化 `−0.0265896 s`（FL2 在 `t+delta` 与 Super-LIO `t` 比较），但各窗最优为 `−0.035～−0.140 s`，并不一致。按预定规则只应用一个全局时间戳增量 **+0.0265896 s**，不按窗口选择。r520 fit RMSE 降至 **5.2297 cm**、residual 回升至 **629**，cost **68.2644→34.2686**；零偏移却恶化到 **6.7530/7.5141 cm**，`−0.08 s` **4.4936/5.6089 cm**。停止该时间补偿及 FL2 参考分支。
- **PCD**：r518/r520 各 **1,310,720** 点，initial/optimized source order 和 scan/point/timestamp 一致、XYZ 有限、轨迹覆盖 100%，无降采样/空间去重/删除。
- **Decision**：R3 仍 `blocked`。独立算法轨迹并不自动等于适合局部 BA 的独立真值；在缺少可靠时间同步、共同坐标和局部精度证据时，不能继续用其扫窗口或时移。后续若回到运动约束，必须先明确协方差/噪声来源；不得把任意 sigma 的正则项宣称为 LIO 物理量测。

### r521–r523 评估升级：旋转区间 RPE、数据链路审计与重复运行聚合防护

- **r521 归档**：`r521_independent_reference_evidence_sha256.json` 固化 79 项资产，CTest 17/17。本段仅评价已有轨迹/报告，不产生新 PCD。
- **r522 bag 链路审计**：`inspect_bag.py` 增加 metadata/可选消息解码、`header.stamp` 与 bag-time 间隙/逆序审计及 offered/requested QoS 兼容性检查。真实 `eee_03` 全 bag：`/imu/imu` 解码 **70,475** 条，header 逆序 0、bag-time 逆序 0、无效 stamp 0，header 间隔中位约 **5.06 ms**、最大 **16.77 ms**（阈值 50 ms，超限 0）；`/os1_cloud_node1/points` 解码 **1,814** 条，逆序 0、超限 0。QoS offered 为空且未提供 requested profile，记为 `not_checked`；该审计证明 metadata 与时间序列结构，不等价于完整 QoS 匹配验收。结果 `r522_eee03_bag_continuity_qos.json`（`ok=true, strict_warnings_pass=true`）。
- **r523 旋转区间 RPE 接入**：`evaluate_ntu_prism.py` 输出窗口级旋转 RPE（主 baseline `0.1 s`，IMU 陀螺积分参考；任一内部 IMU 间隔超过 `max_gap_s=0.05 s` 时拒绝整个区间而非跳过空洞），包含 median/RMS/P90 以及参考系 z 分量 yaw 同项统计；同时写入 `dataset`、`algorithm_id`、`run_context_config_sha256`、`reference_provenance`、`rotation_protocol`。旋转使用窗口内全部 dense TUM 状态（72），有效 pair 数 64，与位置 GT 关联子集不同；`gt_time_shift_s` 仅作用于位置 GT 查询，不作用于旋转 RPE。
- **r523 真实 60–68 窗口（官方零偏移）**：r473 initial 位置 `n=72` 的 independent paired RMSE **6.3863 cm**、median 5.0395 cm、P95 13.7615 cm，optimized independent **6.5994 cm**（median 4.9783、P95 14.0399）、shared 初始对齐 **6.6177 cm**；旋转 64 pairs initial median/RMS/P90 **0.2844°/0.6273°/0.9887°**，optimized **0.2842°/0.6263°/0.9922°**；yaw（参考系 z）initial **0.0429°/0.1352°/0.1940°**，optimized **0.0475°/0.1350°/0.2000°**；IMU 区间 `{ok:64}`。零偏移/`−0.08 s` 报告分别见 `r523_r473_initial_60_68_zero_prism.json`、`r523_r473_initial_60_68_m080_prism.json`。
- **固定 `−0.08 s` GT 查询敏感性**：位置 `n=70`，initial **2.4485 cm**、optimized **2.6868 cm**（shared 2.7337）；旋转结果与零偏移完全相同，因为该评估不使用 GT 时移。这仍是官方协议外的敏感性口径，不是时钟修复；两类结果必须分开引用。`r522_r473_initial_rot01.json` 为全段 1,376 状态诊断，不是 60–68 窗口证据，不得当作窗口结果。
- **独立 FL2 参考对照的旋转口径**：r518 optimized 零偏移位置 **5.8273 cm**（shared 6.0553），rotation optimized median/RMS/P90 **0.2928°/0.6237°/0.9670°**、yaw **0.0448°/0.1329°/0.2098°**；r520 全局时移 optimized **6.7530 cm**（shared 7.5141），rotation **0.2809°/0.6246°/0.9872°**、yaw **0.0470°/0.1384°/0.1943°**。四组结果的旋转指标量级接近，说明旋转 RPE 不能代替位置客观评价，也未提供新的采用依据。
- **重复运行聚合防护**：`aggregate_evaluation.py` 仅在 dataset、algorithm_id、`run_context_config_sha256`、bag、窗口、评价协议、GT 查询偏移、paired timestamps 与对齐语义一致时合并；缺失 `algorithm_id` 时以 `unidentified:<run>:<path>` 隔离，缺失 bag 等关键 provenance 时标记 `comparable_group=false`。rotation 数值按独立 arm 聚合（median/RMS/P90/yaw 与 n_pairs），不与位置指标混合。r523 四份不同算法/协议报告聚合为 4 组，`run_count` 均为 1，未伪造重复分布。
- **验证**：新增 `test_evaluation_regression_gates.py` 共 **12 tests**（旋转 gap 拒绝、yaw P90、QoS 与逆序、聚合 provenance/算法隔离/旋转分布、窗口旋转与 CLI provenance），Release CTest **18/18**，`py_compile` 通过；日志 `r523_ctest.log`、`r523_unit_tests.log`。
- **尚未实现（用户方向仍开放）**：`hf_theta`、`sep_cm` 地图分层指标与大扰动/多圈重访偏移、多数据集/跨场景 benchmark 矩阵、长序列 RSS 峰值/单帧与端到端延迟分位数/退出同步写入磁盘完整性的自动门禁尚未接入 E；当前没有真实测量或阈值，不能标记通过。
- **Decision**：R3 仍 `blocked`。本轮只升级评估、审计与聚合防护，不改变默认算法路径、不宣称精度通过或优于 FAST-LIVO2。

### r524 地图分层诊断与轨迹高频旋转指标接入

- **实现**：新增只读采样诊断 `diagnose_map_layers.py`，对二进制 PCD 做确定性 150k 采样（评测采样，不写回/不改输入；拒绝 `--output` 覆盖输入）：① kNN 局部平面厚度；② 迭代 RANSAC 平面带（`plane_h=0.6 m`）与 1 cm 法向直方图，`sep_cm` 为平滑直方图显著峰（≥12% 峰值、≥4 cm 分离）的间距；③ TUM 轨迹 `hf_theta = 0.5*||log(R_k^T R_{k+1}) - log(R_{k-1}^T R_k)||`（度，3-tap，依赖状态间距）。明确标注为几何/运动一致性诊断，不是独立逐点真值或精度验收。
- **真实 r520 60–68 窗口诊断**（初始/优化 PCD 各 1,310,720 行，采样 150,000，seed 524；轨迹按 `run_context` 窗口 `1609060394.8517046–1609060402.7577` 过滤）：局部 kNN 厚度 initial p50/p90/p95 **23.11/133.44/205.75 mm**、>5 cm **30.85%**、>10 cm **14.74%**；optimized **25.43/139.25/208.68 mm**、>5 cm **33.13%**、>10 cm **16.10%**，该采样下厚度略恶化，不支持“中层地图几何改善”。
- **平面分层**：initial 检出 4 个平面、3 个多峰、`sep_cm` 4–22 cm；optimized 检出 2 个平面、1 个多峰、`sep_cm` 4–12 cm。真实场景直方图峰含杂物/非平面/平行面贡献，平面数与峰数下降不能当作分层改善；无验证阈值，不得标记通过。
- **轨迹 `hf_theta`**：窗口内 72 状态（70 个 hf 样本、中位 dt 0.1024 s），initial median/P90/RMS/max **0.1913°/1.0094°/0.5644°/1.7912°**，optimized **0.1920°/1.0168°/0.5652°/1.7983°**，较 initial 略增，未显示旋转高频抖动改善。`trajectory/initial_dense.tum` 与 `optimized_dense.tum` 含全段 1,653 状态（1609060335–1609060516）；未做窗口过滤的整段值不得当作 60–68 结果。
- **验证**：新增 `test_map_layer_diagnostics.py` 5 项测试（双平面 `sep_cm` 19–21 cm 与单平面无峰、平面 kNN 厚度、恒定角速率 `hf≈0` 与 +2° 扰动峰值约 2°、不可覆盖输入、CLI JSON provenance）；Release 重建后 CTest **19/19**，`py_compile` 通过。证据 `ntu/evaluation/r524_map_layer_diagnostics.json`、`r524_ctest.log`、`r524_map_layer_tests.log`。
- **未覆盖/未实现**：大扰动/多圈重访偏移诊断、多数据集/跨场景 benchmark 矩阵、RSS/延迟/落盘完整性门禁仍待接入；当前无真实测量或阈值，不得标记通过。R3 仍 `blocked`，本轮不改变默认算法/配置，不产生新 PCD。

### r525 全新建图轮次产出 PCD 与全量审计

- **运行**：在当前 HEAD（`ef45bba`）Release 重建后，用默认 E 行为跑 `eee_03` 60–68（9 最近 KF、30 次迭代、`--tum-lidar-origin`、`--no-visual`、无 FL2 参考），run `r525_e_geometry_60_68_pcd`。关联 LiDAR 观测 1,016、有效 KF 9/9、`ok=1`，cost **46.5379 → 43.3401**，与 r473 冻结基线逐值一致，说明本轮为可复现的基线建图而非新调参。
- **PCD 产出**：`initial_geometry.pcd` 与 `optimized_geometry.pcd` 各 **41,943,292 B / 1,310,720 行 / 80 个 scan**，字段 `x y z intensity scan_id point_id timestamp`，`DATA binary`；输出合同 `rgb_voxel_size=0`、`voxel_downsample=0`、`spatial_dedup=false`、`keep_duplicate_source_points=true`、审计删除 0 点，未做体素化或跨帧去重。
- **全量审计**（`r525_pcd_full_row_audit.json`，200k NN 采样仅诊断）：XYZ 全有限（非有限 0）、`unique_source_key_count=1,310,720`、重复键 0；initial/optimized 逐行 `scan_id/point_id/timestamp` 完全一致（1,310,720 行，`source_order_exact=true`）；点时间覆盖率 1.0（插值 1,310,720、gap/before_start/after_end 均 0）。位移统计 mean 16.94 mm、median 12.95 mm、p95 43.65 mm、max 205.76 mm，>5 cm 占 2.84%，仅为两次重建的世界坐标变化，不是逐点精度。
- **轨迹口径**（窗口 `1609060394.8517046–1609060402.7577`，72 状态）：零偏移 initial **6.3863 cm** → optimized **6.5994 cm**（shared 6.6177）；`−0.08 s` 敏感性 initial **2.4485 cm** → optimized **2.6868 cm**（shared 2.7337）。区间旋转 RPE（0.1 s，IMU 64/64 ok）initial median/RMS/P90 **0.2844°/0.6273°/0.9887°** → optimized **0.2842°/0.6263°/0.9922°**，yaw 中位 0.0429°→0.0475°。优化后位置与偏航均未改善，`gate_passed=false`。
- **结论**：本轮只证明“当前代码能完整建图并产出合规全量 PCD”，不构成精度通过。R3 仍 `blocked`；默认算法/配置未改，证据 `ntu/evaluation/r525_e_geometry_60_68_pcd.stdout.log`、`r525_pcd_full_row_audit.json`、`r525_e_geometry_60_68_zero_prism.json`、`r525_e_geometry_60_68_m080_prism.json`。

## Checkpoint Status

- AC-1/2/3/4/5/11/13: 构建、单元测试或真实运行证据已具备；AC-2 全 bag 确定性比对和 AC-13 新 run provenance 已于 r371–r374 补齐。AC-6 不在此列：多窗口稳定真实改善未证明，且新增独立参考结果均为负。
- AC-7/8/9/10/12: 代码/合成测试部分完成，真实验收证据不足，不标记为通过。
- AC-14: Bright 审计和真实窗口/PCD 已完成；Retail FL2 已由用户指定为工作真值，但缺失数据集、多轮重复和 E10 superiority 未完成。

## Final Disposition — 2026-12-18 方案 E 放弃/封存

- **决定**：方案 E 停止推进，状态记为 **ABANDONED（放弃并封存）**，R3 保持 `blocked`。不改变任何历史负结果；不再新增算法实验，也不得将 PCD 合规、着色率、重建位移或自洽 cost 下降表述为精度通过或优于 FAST-LIVO2。交接入口见 `solution_e_high_precision_mapping/CLOSURE_20261218.md`。
- **放弃依据**：r463–r525 的连续 LiDAR BA、最近 KF、参考面排除、固定旋转、扩展上下文、IMU、独立 FL2 参考与全局时移在五窗/敏感口径下均未稳定改善（多数变差或口径相反）；r523–r524 旋转 RPE、局部厚度与 `hf_theta` 未改善。根因是缺少严格同步独立真值、时间/原点/外参口径耦合、参考面自指与地图评价不独立，继续增加复杂度缺乏依据。
- **r526–r527 最终工程交付（不构成精度验收）**：
  - Bright `r527_bright_full_colored`：全量 `reconstruct --start 0 --duration 0 --max-scans 0 --load-images --color`（`config/e_bright.yaml`，轨迹 `pre/post.sorted_dedup.tum`）；输入 16,008,000 点 → `maps/colored_map.pcd` **14,738,287 点 / 646 scan / 530,578,596 B**，着色 13,828,352、未着色 909,935（668 图，`candidate_time_window_s=0`、`occlusion_verified=false`）；`initial_geometry.pcd`/`optimized_geometry.pcd` 各 14,738,287 点、471,625,438 B；`same_source_displacement` mean/p95/max `0.0559/0.151/0.371 mm`（仅世界坐标差，非精度）。
  - Retail `color_full_v2pre_a050_r272`：1355 图，初始/优化均为 `retail_street_livo_poses_v2.txt`（无 BA 修正），几何为 `fl2_full_pre_r255/full_v2pre_a050_r271` 的保守 0.5 世界位移混合；输入 32,520,000 点 → `maps/colored_map.pcd` **29,408,784 点 / 1351 scan / 1,058,716,488 B**，着色 24,290,067（primary 22,502,121 + fill pass 1,788,946）、未着色 5,118,717；`occlusion_verified=false`。
  - 两份成品合同：`rgb_voxel_size=0`、`voxel_downsample=0`、`spatial_dedup=false`、`keep_duplicate_source_points=true`、`points_removed_by_audit=0`；非有限 XYZ 0、唯一源键数=点数、重复源键 0；Retail 时间覆盖 1.0（非精度）。sha256：Bright `65f61f925bffa2a657b4e291b1abcd7cf4dffb639c4c76ba7f7725cae6b7e96a`、Retail `d19bccff583915ed2081817f58857a1dbfc75adfcac814e5f056a5da2e5feb37`（均为头部修补后值）。
  - **rgb 头部修复 `c01bc0c`**：writer 曾把打包 rgb 声明为 `TYPE F` 导致 CloudCompare 只显示 intensity 标量；改为 `TYPE U` 并写 uint32、增测试断言，Release CTest **19/19**；两份成品仅修补 header 类型字母（payload 未动，不涉及点编辑/降采样/去重）并重算审计。
- **封存**：r526 失败/截断目录、重跑 retail r527 目录已删，2026-12-17 清理回收 50.11 GB；代码、证据与最终 PCD 保留。文档以上述放弃标注与 `CLOSURE_20261218.md` 为准；如未来重启，须先满足明确同步独立真值、统一冻结时间/原点/外参、独立地图参考与预设 R3 门槛（见 CLOSURE 第 6 节）。
