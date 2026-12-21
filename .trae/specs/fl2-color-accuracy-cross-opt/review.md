# FL2 点云着色精度交叉对比与优化 - Independent Review

- [x] CP-R1: 现有运行可比较性审计完整，缺失数据未填零或跨窗口排名
  - **Type**: `rule`
  - **Covers**: AC-1, TR-1.1, TR-1.2, TR-1.3, TR-3.3
  - **Evidence**: **PASS R1/R2/R3**：`evidence_manifest.json` 核对 11 个运行目录及 FA/FB/FC 的 TUM/trace；缺失逐帧点云的组标为 `needs_replay`，阻塞组标为 `blocked`，未把 null 填零或跨窗口排名。

- [x] CP-R2: 评价器坐标/PCD/时间/遮挡口径正确，拒绝计数与确定性实测通过
  - **Type**: `rule`
  - **Covers**: AC-2, TR-2.1, TR-2.2, TR-2.3
  - **Evidence**: **PASS R2/R3**：I-1 已修复，scan/native/PCD 的 `T_il→T_ic` 链有非单位外参测试；188 entries 的 recorded `T_wi` 与 world 重建对账通过。Python 14/14 OK；Retail 官方 PCD raw/undistorted 与拒绝计数齐全，重复 JSON SHA256 均为 `2ebacb51…f7218`。

- [x] CP-R3: 至少一个 F0/真实视觉因子组完成同点集配对，并有单变量时间/位姿对照
  - **Type**: `rule`
  - **Covers**: AC-3, TR-3.1, TR-3.2
  - **Evidence**: **PASS R2 窄口径/R3**：F0 后段与真实 applied 的 FB 均完成各自同点集、同图像、固定相机位姿源配对及逐 scan 轨迹—颜色关联；完成时间 offset、exact/nearest/interpolate、IMU gate 与位姿源单变量对照。结论不声称 F0-vs-FB 跨世界系绝对排名。

- [x] CP-R4: 候选优化有明确开关/回退、构建测试与接受/拒绝证据，未放宽安全门限或改变 A/B/C 主算法
  - **Type**: `rule`
  - **Covers**: AC-4, AC-5, TR-4.1, TR-4.2, TR-4.3, TR-6.1, TR-6.2
  - **Evidence**: **PASS R2/R3**：离线高频 IMU 图像位姿仅作为显式分析候选；在线 B 候选因 PCD/有效点下降 16.6% 且出现 `0/N` 帧而拒绝默认开启；IMU 跳变门控和统一时间偏移为负结果。开关默认保持原行为，未放宽门限；split CTest 2/2、visual adapters 1/1。最终 status 中 A/B/C 既有 dirty 文件仍在且未回滚/暂存/提交；本轮交付 hash 与检查覆盖 D/FL2/spec，但并发工作树的时间归因不能仅凭 `git status` 单独证明。

- [x] CP-R5: 独立后段和第二数据集验证报告共同样本、95% CI、覆盖、几何/纹理代价及失败边界
  - **Type**: `rule`
  - **Covers**: TR-5.1, TR-5.2
  - **Evidence**: **PASS R2/R3**：Retail 后段 42 scans、5,500,355 共同观测，LOV 28.239106→21.650650，5-scan 块 CI [-6.733108,-6.267546]，42/42，过滤后观测 -0.113%；banner4 36 scans、3,349,643 共同观测，LOV 29.471607→28.608296，块 CI [-1.057396,-0.418554]，32/36，并有厚度/纹理分层与高纹理 P90 +0.343 的边界披露。

- [x] CP-U1: 证据链与结论边界达到可解释阈值，不把自一致性当绝对真值
  - **Type**: `rubric`
  - **Covers**: AC-6, TR-2.4, TR-5.3, TR-6.3
  - **Scale**: 1–5
  - **Anchors**: 1 = 混用轨迹/点集且无覆盖；3 = 同窗口基本对照但缺留出/几何；5 = manifest→逐帧→共同观测→分层/patch 可对账，样本、限制、失败与复现齐全
  - **Pass Threshold**: >= 4
  - **Evidence**: **4/5 R2/R3**：manifest、逐 scan/图像观测、共同键、LOV、iid/时间块 CI、覆盖、几何/纹理分层、失败候选与复现 hash 可对账；扣分限于无独立真值、遮挡为 z-buffer 近似、第二数据集仅一个短窗且高纹理 P90 变差、历史缺失点云组不能重算，以及在线覆盖下降机制未完全归因。

## Review History

### Review R3
- **Result**: `pass`
- **Evidence**: 复核 R2 窄口径结论及剩余文档一致性；CP-R1..R5 全部通过，CP-U1=4/5，I-1/I-2/I-3 已完成。关键数值与 `compare_f0late_blocks.json`、`compare_b4_blocks.json`、`compare_fb.json`、official repeat hash 和最终测试日志一致。
- **Documentation corrections**: Task 4 不再把旧 `FV_native6` 颜色结果作为验收证据；FB 的非零逐 scan 行明确为 scan sequence=40，与真实 factor applied seq=4/8/18 分开。
- **Findings**: 无新的 actionable finding。保留 R2 advisory：scan 时间相关性以 5-scan 移动块 CI 辅助报告；banner4 图像缓存末端少约 0.18 s；固定 post scan 几何时层内 LOV 差不是几何变化量。

### Review R2
- **Result**: `fail`（窄口径）
- **Evidence**: CP-R1/R2/R4/R5 pass，CP-R3 fail，CP-U1=4/5。复核确认 T_il、共同键、LOV、iid/块 CI、覆盖和 official hash 均可复算。
- **Findings**:
  - **I-4（actionable, high）**：TR-3.1 缺逐 scan 轨迹—颜色关联，且 F0/FB 是各自点集，不能称跨组绝对排名。已补 `fb_traj_color.*`、`f0late_traj_color_scan.*`，并收窄 TR-3.1 表述。
  - **I-5（actionable, medium）**：调参窗厚度差值误用旧全窗文件。已改为窗口版 -3.124735/-4.101605/-4.872192；根目录误生成 `.json` 已删除。
  - **Advisory**：固定 post scan 几何时，层内 LOV 差不是几何变化；已在 Task 5 说明。banner4 缓存末端少约 0.18 s，已改为截至 1590195532.92 s。
  - **历史限制**：FV_native6 旧索引无 `extrinsic_il/point_frame`，颜色数值不能证实坐标口径；已降为历史假设，新 recorder 写外参，native evaluator 对旧格式默认 fail-closed。

### Review R1
- **Result**: `fail`
- **Evidence**: 独立只读审查核对 JSONL/NPZ、CI、trace、hash 与代码。CP-R1 pass；CP-R2/R3/R4/R5 fail；CP-U1=2/5。
- **Findings**:
  - **I-1（actionable, high）**：scan 点已通过 `entry.extrinsic_il` 转到 IMU，但 `color_accuracy_scan_multiview.py` 和 `color_accuracy_native.py` 以 `T_il=I` 构造 `T_ic`，遗漏非零杆臂；所有 scan 颜色指标必须修正并重算，增加非单位 `T_il` 与 recorded-world 对账测试。
  - **I-2（actionable, high）**：后段“完整观测 7,609,430/7,663,609”包含全部 66 scans；按后段过滤应为 5,749,797/5,743,219，不能据此声称覆盖增加。共同键/CI 可保留至外参修复后重算。
  - **I-3（actionable, medium）**：banner4 需同口径几何/覆盖变化；最终 split CTest 日志需落到 evidence；A/B/C mtime 不能证明越界，但最终差异清单需明确本轮实际编辑边界，不能声称仅凭 status 完全排除并发修改。
  - **Advisory**：scan bootstrap 忽略相邻 scan 时间相关，CI 可能偏窄；保留该限制，必要时加时间块 bootstrap。

## Review Issues

### Issue I-1: 修正 scan 评价的 IMU-LiDAR 外参链并回归
- **Status**: `completed`（R2 复核通过，R3 确认）
- **Priority**: high
- **Depends On**: None
- **Discovered By**: Review R1
- **Description**: 每个 run/scan 使用其 `extrinsic_il`（至少用对应 run 的实测 `T_il`）计算 `T_ic=T_il@T_lc`，并验证扫描点世界坐标与录制 `T_wi` 一致；原生 native scans 同样处理。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-4
- **Test Requirements**:
  - `rule` TR-I-1.1: 非单位 T_il 的像素投影与显式 LiDAR→IMU→camera 链一致；真实 frame 的世界点对账通过。
  - `rule` TR-I-1.2: 关键 Retail/banner4 观测、LOV、CI、分层全部用修正版本重算，旧结果标记作废。

### Issue I-2: 按声明时间窗重算覆盖并修正文档
- **Status**: `completed`（R2 复核通过，R3 确认）
- **Priority**: high
- **Depends On**: I-1
- **Discovered By**: Review R1
- **Description**: 观测总数、点数、图像数和覆盖率均按 scan/image 时间窗过滤；共同样本与全体样本分开报告。
- **Acceptance Criteria Addressed**: AC-3, AC-4, AC-6
- **Test Requirements**:
  - `rule` TR-I-2.1: 后段总观测与 scan/image 过滤后的 NPZ 行数一致，覆盖增减方向由实数得出。

### Issue I-3: 补齐第二数据集几何与最终交付证据
- **Status**: `completed`（R2 复核通过，R3 确认）
- **Priority**: medium
- **Depends On**: I-1
- **Discovered By**: Review R1
- **Description**: 重算 banner4 共同键几何/纹理分层及覆盖，保存最终 CTest 日志和差异边界；记录 bootstrap 时间相关性限制。
- **Acceptance Criteria Addressed**: AC-4, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-I-3.1: banner4 各层行数、LOV 差值和总体覆盖可对账；最终测试日志存在且退出码 0。
