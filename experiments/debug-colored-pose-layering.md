# Debug Session: colored-pose-layering
- **Status**: [OPEN]
- **progress_status**: collecting
- **Issue**: 用户确认明显分层出现在有色点云，判断为位姿错误；需区分几何保存位姿错误、轨迹跳变、取色位姿不同源和图像分段/时间选择错误。
- **Evidence Source**: 现有回放日志、`mat_out.txt`、`lidar_poses.txt`、PCD 分段映射；如需新增证据，优先复用现有本地日志路径。
- **Evidence Directory**: `/tmp/livo_pose_diag/colored-pose-layering`
- **Log File**: `/tmp/livo_pose_diag/colored-pose-layering/trae-debug-log-colored-pose-layering.ndjson`（仅在 HTTP 传输启用时生成）
- **Debug Server**: 未启动
- **Project Root**: `/home/ywj/git/Super-LIVO`

## Reproduction Steps
1. 对比 `/home/ywj/slam_data/output/livo_20261210_165159_full534_origpcl_i1m120_km1` 与 `..._km1_nofilter` 的有色点分层。
2. 使用同次运行的 PCD、`mat_out.txt`、`lidar_poses.txt` 和逐段取色日志定位异常时段。
3. 先做只读分析；未经证据确认不修改业务逻辑或外参。

## Hypotheses & Verification
| ID | Hypothesis | Likelihood | Effort | Evidence |
|----|------------|------------|--------|----------|
| A | PCD 分段保存变换与点所在坐标系不一致，或 IMU/LiDAR 外参、段首段末位姿混用 | High | Medium | Pending |
| B | LIO/VIO 轨迹局部跳变或漂移，不同时间观测同一物体形成几何重影 | High | Medium | Pending |
| C | RGB 投影位姿与几何落图位姿不同源，颜色贴到错误表面 | High | Medium | Pending |
| D | `k=-1` 在分段边界或异常延迟段选错图像，造成颜色错位 | Medium | Low | Pending |
| E | 回放调度/掉帧改变 VIO 状态并诱发局部位姿分叉 | Medium | High | Pending |

## Known Evidence
- `k=-1` 只替换取色图像，不直接移动 XYZ。
- `color_pose_at_image_time=false` 时，原实现仍使用原 VIO 位姿或 LIO 段末位姿；更确定的缺陷是：`k=-1` 在这些位姿选定之后才换图，VIO 分支还完全忽略 `color_pose_at_image_time`。
- 诊断回放 `..._posedeg_diag` 共 22,343,817 点；3,569 个 `color_project` 块的 `saved_before/n` 连续覆盖完整 PCD。VIO 1,767 块/8,531,710 点，LIO 1,802 块/13,812,107 点。
- 1,767 个 VIO 块的 `vio_before` 与首段 `lio_world` 位姿逐项完全一致；`vio_after` 的修正平移中位 3.2 mm、p99 20.1 mm、max 40.0 mm，旋转 p99 0.46°、max 0.86°。5 m 处投影位移 p99 4.4 cm、max 9.2 cm，10 m 处 max 16.7 cm。该量只说明潜在跨状态不一致，不等于已证实的 XYZ 分层。
- `lio_world` 的 `body0/world0`、p/q 与 `T_IL` 变换自洽；拆分脚本逐点复制原 XYZ/RGB，校验 `xyz_rgb_exact_match=true`，排除 PCD 拆分和世界变换公式错误。
- 本次回放 `guard_skip=0`，排除坏帧护栏跳过 LIO 后仍保存的假设。
- 同扫描跨段局部平面测试只获得少量有效面元，跨段法向差绝对中位约 2.1 mm、最大 8.7 mm；尚不足以证明图像边界拆段造成明显 XYZ 分层。
- 固定在线 `td=false` 回放正常完成，总点数仍 22,343,817，但仅 72,529 点有色（0.32%），26 s 后 VIO 大量过期。该实验不可用，也不能作为修复。
- 旧版 3,452 个可插值块的同一点集虚拟投影对照：原基准相机位姿与 `selected_image_time` 位姿在 5 m 处的像素差中位约 4.65 px、p90 约 12.46 px、p99 约 23.0 px、max 37.5 px；30.7 s、142.6 s、50.6 s 等块中位约 30–38 px。这是两种时刻位姿的理论投影差，不是实测重影宽度，也不证明图像时刻位姿一定更符合真实钟差。
- 尚无用户所指具体分层时刻/截图；全局外部渲染未见明显两车/两层地面，局部指标存在 3–8 cm 候选但并非唯一根因证据。

## Log Evidence
- 原始日志：`/home/ywj/slam_data/output/livo_20261210_165159_full534_origpcl_km1_posedeg_diag/launch.log`
- 精确 VIO 修正：`vio_corrections_exact.npy`；统计脚本 `vio_correction_exact.py`
- 固定 TD：`/home/ywj/slam_data/output/livo_20261210_165159_full534_origpcl_km1_fixedtd/log/pcd/split_verification.json`
- 图像时刻位姿对照回放：`/home/ywj/slam_data/output/livo_20261210_165159_full534_origpcl_km1_imagepose`（已完成）。仅在 `k!=0` 时按实际 `selected_image_time` 从 LIO 历史插值取色位姿；失败则保留几何并不着色；`k=0` VIO 路径不变。结果见下，未证明改善。

## Additional Negative Evidence
- 原始 `/livox/lidar` 1,807 帧：每帧约 100 ms，point offset 从 0 到 99.83–100.39 ms，帧间首尾间隙约 10 µs，无回绕、负 offset、>0.2 s 或明显重叠。
- 同一扫描跨段局部平面：有效面元较少，跨段法向差绝对中位约 2.1 mm、最大 8.7 mm，不足以证明图像边界拆段导致 XYZ 分层。
- 对 27–32、62–70、138–146、155–168 s 的 602 个块做邻域平面残差检验：VIO 块 298 个，观测块法向中位数与 `T0→T1` 预测修正量相关系数仅 0.084；各窗口 -0.172 至 +0.150。不支持把 XYZ 分层主因归于 VIO 前后状态不一致。
- 受控同点同图投影比较（14 组，旧基准位姿 vs `selected_image_time` 位姿）：trim5 边缘距离全距平均 3.358→3.460 px，仅 5/14 块改善；近距 3.279→3.449 px，中位距离 1.450→2.261 px。机械按图像时刻插值没有通过验证，不能称为修复。
- `..._km1_imagepose` 完整回放正常结束，总点数 22,343,817，有色 6,829,692，未上色 15,514,125，XYZ 全有限、拆分逐点一致；仅 2 个有色点原图 RGB 为黑色。`selected==pose_t` 对所有实际取色块成立，只有首帧/无图块为 -1。该版本仅作为“图像时刻位姿”反例对照，不推荐覆盖最优版。
- 图像在线校正后的帧间隔 p50 99.99 ms、p99 100.49 ms，无负间隔；13 个约 200 ms 间隔对应丢帧。没有发现 td 更新导致图像时间倒退或突发跳变。

## Verification Conclusion
“k=-1 换图后仍沿用原基准位姿”是确定的实现不一致，但按实际图像时刻插值的单因素实验未改善边缘贴合，反而近距略差，说明 -1 可能在补偿固定钟差，不能据此认定根因或推荐该修改。XYZ 分层仍未定位：VIO 修正、原始雷达时间戳、PCD 变换/拆分、护栏跳帧均缺少支持证据。需要用户给出具体时间/地物/截图，或继续以更大范围的逐扫描几何配准定位。

## Final Evidence Gate
- **Evidence Sources**: 精确 `POSEDIAG`、完整 PCD 区间、VIO 前后状态、固定 TD 对照、拆分校验、原始雷达 CDR 时间、邻域平面残差、受控同点同图边缘比较
- **progress_status**: blocked_on_localized_observation
- **Hypothesis Conclusions**: A/B INCONCLUSIVE；C/D 的代码不同源 CONFIRMED，但图像时刻修复 REJECTED as improvement；E 暂无证据；护栏、PCD 拆分/世界变换公式、原始雷达时间回绕、VIO 修正主导 XYZ 分层均缺少证据/基本 REJECTED。
