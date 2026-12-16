# B-Lite 彩色点云地图光度/几何 ESKF - 实施计划

## Task 1: 固定 Patch 光度模型与数值 Jacobian
- **Status**: `completed`
- **Completion Evidence**: `photometric.hpp` 实现双线性灰度/导数、曝光拟合、H 和 Patch 信息压缩；`test_photometric` 中心差分最大 scaled error≈3.34e-10，压缩 HᵀH/Hᵀr 等价测试通过，CTest 8/8。
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 新增 `photometric.hpp`：地图 Patch、每帧冻结 gain/bias、灰度双线性采样与空间导数、投影偏移、1×18 光度行。
  - 统一 `r=I_ref-(gain*I_cur+bias)`、`H=gain*∂I/∂uv*∂uv/∂δx`，经过相对运动映射到 18 维。
  - 完成有限差分、RGB/灰度无关性、边界和曝光测试。
- **Acceptance Criteria Addressed**: AC-2, AC-3
- **Test Requirements**:
  - `rule` TR-1.1: 六个位姿方向和完整 Patch 的解析/数值 Jacobian 误差满足 spec AC-2，并输出最大误差。
  - `rule` TR-1.2: 同一图像、同一投影和单位曝光时残差为 0；gain/bias 拟合可恢复合成亮度变化，参数在后续线性化中保持不变。
  - `rule` TR-1.3: 越界、Patch 不完整、非有限灰度/位姿和非法噪声均返回明确拒绝，不产生 NaN。

## Task 2: 有界历史彩色/灰度地图存储
- **Status**: `completed`
- **Completion Evidence**: `ColoredMapStore` 实现严格 `source_frame<current_frame`、固定世界点快照、FIFO 容量、epoch/clear；`test_colored_map_store` 覆盖非法项、代际、FIFO、最近优先和候选上限，CTest 通过。
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 新增地图项：固定 `p_w`、整数参考中心相对投影的偏移、参考灰度 Patch、来源 frame/time、map epoch、RGB 参考值（供审计，不参与灰度残差）。
  - 只从当前帧观测完成后的扫描添加；按纹理梯度筛选，有界 FIFO/淘汰；map epoch 改变时清空。
  - 提供候选遍历和来源 frame 审计，不修改 Super-LIO 的 ivox 或 PCD。
- **Acceptance Criteria Addressed**: AC-1, NFR-3
- **Test Requirements**:
  - `rule` TR-2.1: 第 N 帧添加项在第 N 帧候选中不可见、第 N+1 帧可见，且 `p_w` 后续不随位姿改变。
  - `rule` TR-2.2: 容量不超过配置上限，淘汰顺序确定；epoch 变化后 size=0 且旧项不能参与观测。

## Task 3: 几何与光度统一 ESKF 更新器
- **Status**: `completed`
- **Completion Evidence**: `visual_update.cpp` 将几何 2D 块与光度压缩块放入同一 H/r/R；真实 ESKF 仅光度扰动测试通过，关闭光度的 H/b 与空光度集合一致；固定接受集合防止迭代中 Patch 复活，失败/代价上升回滚测试通过。
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 扩展 `ObservationSet` 和迭代累加器，在现有 2 维几何块后追加每个有效 Patch 的灰度像素行；R 为对角灰度噪声。
  - 首遍进行 Patch 有效性、RMS 和平均创新检查；固定已接受 Patch 集合供 ESKF 迭代重线性化。
  - 分开记录几何/光度 cost、有效像素/Patch、拒绝原因；关闭光度时严格走原路径。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-4
- **Test Requirements**:
  - `rule` TR-3.1: 几何+光度、仅光度、光度关闭三种输入的 H/r/R 行数、维度和数值符合契约。
  - `rule` TR-3.2: 真实 ESKF 合成扰动后光度/总代价下降，P 有限对称；失败/代价上升回滚到同一 x/P/gravity。
  - `rule` TR-3.3: 光度关闭时既有 projection/eskf_update/perturbation 测试和结果不变。

## Task 4: 在线接线、配置与逐帧审计
- **Status**: `completed`
- **Completion Evidence**: 在线每帧先取历史地图、再更新 ESKF、最后以固定 LIO host 世界点建图；参数进入 run_info/recording，summary 增加光度/分项 cost/gain/bias，`*_photometric_patches.csv` 记录来源与拒绝。完整两袋审计中 source_frame>=lio_frame 为 0。
- **Priority**: high
- **Depends On**: Task 2, Task 3
- **Description**:
  - 在 `PostDeltaExternalObserve()` 中先使用历史地图构造光度观测并更新 ESKF，随后添加当前帧地图项；**坐标口径更正（2026-12-15 全量验证）**：建图使用更新前保存的 host 与已去畸变 body cloud，`p_w` 插入后固定，并非用 post-update host 对同一 body cloud 再做一次变换。完整后验轨迹重建由 `b-lite-full-validation-20261215` 的 B5 单独评价。
  - 增加 `visual_lite.photometric_enabled`（实验默认 true）、地图容量、每帧新增、Patch 半径、灰度 sigma、RMS/NIS 门限等显式参数；运行脚本记录配置。
  - 输出 `photometric_summary.csv` 和逐 Patch/pixel 汇总；保留现有几何审计，新增光度字段和 map source frame。
- **Acceptance Criteria Addressed**: AC-1, AC-3, AC-4, AC-7
- **Test Requirements**:
  - `rule` TR-4.1: 连续两帧离线/集成测试证明只使用历史地图，map epoch、source/host stamp 和图像 ID 正确。
  - `rule` TR-4.2: SHADOW 执行地图构建、光度线性化和审计但不调用 ESKF 更新；关闭开关时不创建/使用光度观测。
  - `rule` TR-4.3: 配置实际进入节点并写入 run_info/recording，计数满足 `candidates=accepted+rejected` 的可解释闭合。

## Task 5: Bright 短窗归因与 SHADOW/ON 安全验证
- **Status**: `completed`
- **Completion Evidence**: 修复审查发现的压缩维度、曝光冻结、加权 raw cost、计数闭合和回滚审计问题；Release CTest 8/8、Eigen 断言构建核心 3/3 通过。预先注册 `source_frame % 5 == 0` 的来源帧留出，留出项不参与曝光/H/r/R/训练 cost/门槛。最终 Bright 20 s ON：176 个候选处理帧计数闭合，170 APPLIED、4 个固定 Patch 迭代越界、1 个更新后验证回滚、1 个观测不足；169 个有配对样本的提交帧共 8,855 Patch，聚合留出 SSE 为更新前 93.35%，但 119 帧改善、50 帧恶化，帧比值 P95=1.261，Patch 5,057 改善/3,790 恶化/8 不变。回滚帧恢复先验后 84 个配对 Patch 全部 unchanged。证据在 `photo_holdout_bright20_on_final_r1/photometric_holdout_summary.json`。
- **Decision**: 当时留出评价已完成，但“稳定跨帧泛化/收益”未成立，因此原计划不运行完整 ON，也不据此宣称 ATE/RPE 或彩色精度提升。随后用户于 2026-12-15 明确要求“开光度跑完整”，完整 ON 已按同一算法参数执行并记录于 Task 6；该执行不构成精度收益证据。
- **Priority**: high
- **Depends On**: Task 4
- **Description**:
  - 先跑 Bright 20–40 s 短窗，检查地图纹理通过率、Patch RMS、gain/bias、有效帧和轨迹变化；不做参数扫描。
  - 对比纯几何关闭光度、SHADOW 光度、ON 光度；必要时用固定历史地图和留出帧/像素检验泛化。
  - 若出现系统性错误，回到时间/外参/地图语义定位，不用信息 cap 或权重掩盖。
- **Acceptance Criteria Addressed**: AC-4, AC-6
- **Test Requirements**:
  - `rule` TR-5.1: SHADOW 与同口径基线 TUM/XYZ 逐位一致；ON 的每帧 applied/rejected/rolled_back 与状态审计一致。
  - `rubric` TR-5.2: 归因质量；1=只报告训练 cost；3=有几何/光度分项和拒绝统计；5=同时有留出、跨帧覆盖、失败分类和无真值限制；阈值 >=4。
  - `rule` TR-5.3: 短窗明确标记为机制验证，不作为完整序列或 ATE 结论。

## Task 6: Bright/Retail 完整回放与 PCD 交付
- **Status**: `completed`
- **Completion Evidence**: 修复后最终源码重跑 Bright 660 帧/14,665,863 点、Retail 1,348 帧/28,606,587 点完整 SHADOW，run_audit 均 PASS；alpha 视图 8,878,400/18,219,007 点且逐记录校验通过。与 photometric-disabled 完整 run 的 TUM、XYZ、RGBA 逐字节一致，无体素化/空间合并/去重。最终 SHADOW run 为 `photo_fix2_bright_full_shadow_r1`、`photo_fix2_retail_full_shadow_r1`；汇总 `photometric_fix2_full_shadow_geometry.json`、`photometric_fix1_summary.json`。**随后按用户明确指令执行完整 ON**：`photo_full_on_bright_holdout_r1_r1` 收到完整 `imu=13515/lidar=667/image=668`，`photo_full_on_retail_holdout_r1_r1` 收到 `imu=27447/lidar=1355/image=1355`；两者均正常结束、run_audit PASS、全量 PCD 与 alpha=255 视图逐记录校验通过，无体素化/空间去重。Bright 533 APPLIED、7 Patch 越界失败、1 回滚；Retail 940 APPLIED、17 Patch 越界、5 几何越界、3 回滚。留出仅评价历史来源帧，不参与曝光/H/r/R/训练 cost；计数闭合和 source_frame>=lio_frame 违规均为 0。提交帧聚合留出 SSE 为更新前 Bright 92.8036%、Retail 95.5619%，但分别仅 332/497、384/683 帧改善，165/299 帧恶化，帧比值 P95=1.3298/2.2247。相对最终 SHADOW 轨迹位置差 P50/P90/max 为 Bright 21.42/31.20/37.02 mm、Retail 7.64/29.44/63.61 mm；姿态差 P50/P90/max 为 Bright 0.2315/0.3436/0.7754°、Retail 0.3797/0.7727/1.1326°。PCD 逐记录比较：Bright/Retail 分别 14,631,024/28,568,388 条 XYZ 改变、2,179,324/5,582,558 条 RGBA 改变；这不是最近点或颜色精度评价。总汇总 `/home/ywj/slam_data/output/b_lite_20261214/photometric_full_on_summary.json`。PASS 仅指完整回放/计数/文件完整性，不表示精度或稳定收益通过；无真值，不宣称 ATE/RPE 或彩色精度提升。
- **Priority**: medium
- **Depends On**: Task 5
- **Description**:
  - 运行 Bright/Retail 完整 SHADOW；仅在 ON 短窗稳定且有明确收益证据时运行完整 ON。新 run 目录不覆盖旧结果。
  - 输出全量 PCD、alpha=255 视图、轨迹 gap、颜色计数、源码/ELF/PCD 哈希和几何一致性比较。
  - 更新 B-Lite 规划执行状态，汇总训练/留出、跨帧限制、拒绝原因和未解决问题。
- **Acceptance Criteria Addressed**: AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-6.1: 两袋完整 run 的 `run_audit.json=PASS`，点数/载荷/alpha 闭合，视图逐字节保留源 alpha=255 记录。
  - `rule` TR-6.2: 原始 PCD 无体素化、空间合并/去重；源码、配置、ELF 和 PCD SHA-256 可追溯。
  - `rubric` TR-6.3: 报告证据边界；1=无依据精度宣称；3=完整但混淆训练/留出；5=口径清晰、限制完整；阈值 >=4。
