# Debug Session: frame-projection-error
- **Status**: [CLOSED]
- **progress_status**: evidence_collected
- **Issue**: 分析 Bright_Screen_Wall 彩色点云帧间投影误差来源，并形成可验证修复方案；不先用固定像素偏移掩盖。
- **PROJECT_ROOT**: `/home/ywj/git/Super-LIVO`
- **EVIDENCE_DIR**: `/home/ywj/slam_data/output/trae-debug/frame-projection-error`
- **LOG_FILE**: `/home/ywj/slam_data/output/b_accuracy/bright/bright_pose_diag04/node.log`
- **OUTPUT_ROOT**: `/home/ywj/slam_data/output`

## Hypotheses
| ID | Hypothesis | Conclusion | Evidence |
|----|------------|------------|----------|
| H1 | 固定 `img_time_offset` 错误是主因 | **REJECTED AS SOLE CAUSE** | 两帧统一 δt 扫描 -50..+50 ms，最佳约 -8 ms，平均误差仅 2.93→2.17 px；各帧最佳 ds/dt 变号 |
| H2 | t_cloud/t_img 错配或取到不同扫描帧 | **REJECTED** | `t_img` 均位于相邻 10 Hz odom 样本之间，α≈0.94–0.99；`t_img-t_cloud` 仅 -1…-6 ms；图像与 bag 逐像素精确匹配 |
| H3 | 10 Hz 后验姿态插值丢失帧内旋转/高频修正，叠加逐帧 LIO 姿态噪声 | **CONFIRMED（主要来源）** | 10 Hz 与 200 Hz 姿态在图像时刻的旋转差中位 0.123°、最大 0.229°；独立图像对拟合 0.089–0.196° 小旋转后，误差 2–3.5→约 0.3 px；200 Hz A/B 部分帧明显改善，但不是全部，说明还有后验姿态噪声 |
| H4 | dense 点去畸变/逐点时间口径错误 | **NOT SUPPORTED AS DOMINANT** | dense body 与 odom 同为帧末状态；本实验静态墙面的跨帧误差可被目标相机的小旋转解释，6DoF 平移无额外收益；尚无逐点 offset_time 字段可做独立残差分层，不能完全排除小幅残差 |
| H5 | 相机畸变/内外参错误是主因 | **REJECTED AS DOMINANT** | 原始图+畸变投影 vs 去畸变图+针孔投影，平均中位误差 2.625 vs 2.647 px（差 0.02 px）；一个共同外参旋转拟合仅将 2.48→2.08 px，远差于逐帧修正的 0.31 px |

## Key Evidence
1. **独立于彩色点云的图像平面检验**：SIFT 匹配 + RANSAC 单应内点 + 墙面平面求交，6 对、4,497 个对应点；当前 `T_wc` 预测相邻帧运动的中位误差 1.95–3.50 px。
2. **旋转可解释绝大部分误差**：仅优化目标帧相机系小旋转，中位误差降至 0.27–0.34 px；加入平移没有改善。约 0.1° 在 f≈1293 px 下约 2.26 px，与实测同量级。
3. **不是统一外参误差**：共同旋转拟合需要约 6.66° 且只把总体中位误差 2.48→2.08 px；逐帧修正仅约 0.09–0.20°，方向逐帧变化。
4. **200 Hz 轨迹对照**：同次 `/lio/imu/odom` 与 `/lio/odom` 对比，图像时刻旋转差 P50=0.123°、P90=0.160°、max=0.229°，平移差仅 0.8–3.7 mm。
5. **端点替换无效**：当前帧末位姿代替插值，平均 pair median 3.30→3.58 px；上一帧端点恶化到 19.78 px。说明不能简单“全部锚定帧末”。
6. **二维时间扫描**：统一 ds=dt=-8 ms 最优但仍有 2.17 px；独立 ds/dt 可到约 0.3–1.7 px，且最优值不统一。

## Repair Plan
### P0：先把诊断口径固定下来（不改算法）
- 彩色路径显式记录并校验 `cloud_stamp`、`image_header`、`t_img`、`pose_bracket`。
- 禁止把 `t_cloud` 改名为“帧首”后继续使用；当前 dense body 实际是帧末坐标系。
- 验收：同帧回投 <0.6 px；图像配对不重复、不跨帧。

### P1：使用 IMU 传播/高频位姿，而不是 10 Hz 后验 slerp
- 为彩色和视觉查询保存 `/lio/imu/odom` 200 Hz 样本，或直接在 Super-LIO 内保留 `propagate_states`，按 `t_img` 做连续姿态插值。
- 点云世界变换也使用同一时间基准的 `T_wl(t_cloud)`；若后续引入逐点时间，则同时保存每点 `offset_time` 并逐点变换，不能只改相机位姿。
- 先离线回放验证，再决定生产订阅；避免把 200 Hz 高频前向预测中的跳变直接当成平滑真值。

### P2：抑制后验姿态的帧间修正噪声（根因修复）
- 记录每帧 `T_predicted_end` 与 `T_corrected` 的相对旋转，以及视觉/LIO 创新；检查 10 Hz 配准修正是否在相邻帧间反向跳变。
- 对用于取色的相机位姿使用连续、受约束的姿态估计：视觉—IMU 平滑/关键帧间优化；不要对世界地图几何做低通或把多帧点云拉齐到当前图像。
- 若只能做小范围在线修正，应以图像直接法/2D-3D 重投影估计**相对当前帧的旋转修正**，设置 ≤0.2° 的硬门限、连续两帧方向一致性检查和失败回退；不得使用全局固定像素偏移。

### P3：相机模型与标定保持一致
- 增加 `image_undistort_enable` 的实际实现；当前该参数存在但 `rectifyBgr()` 总是去畸变。
- Bright 数据两种畸变口径差异仅约 0.02 px，因此不是本次主因，但其他数据集可能受影响。
- 外参保持官方标定；若重新标定，应使用 ≥8 m 的远场标定板并单独验证旋转轴。

## Acceptance Metrics
- 同一墙面相邻帧图像特征预测误差：中位 ≤0.8 px、P90 ≤1.5 px（当前约 2–3.5 px）。
- 1 cm 文字体素的亮/蓝跨帧翻转率显著低于当前 31.9%，纯蓝对照保持约 0%。
- 上方小字正射图的内部孔洞保留，60 帧不再整体填成亮块。
- `feature_geometry`、`visual_factor` 通过；完整回放轨迹 ATE/RPE 不退化。
- 退出段 `corrupted double-linked list` 单独跟踪，不能把它误判为投影修复的一部分。

## Evidence Files
- `image_plane_flow.json`、`fit_rotation_errors.json`、`global_extrinsic_fit.json`
- `pose_timing.csv`、`pose_source_comparison.json`、`ab_high_rate_pose.json`
- `endpoint_pose_ab.json`、`joint_time_offset_ab.json`、`distortion_ab.json`
- `image_stamp_matches.json`、`lio_odom.tum`、`lio_imu_odom.tum`
- 同次运行：`bright_pose_diag04`（含 10 Hz/200 Hz odom bag）

## Final Evidence Gate
- **Evidence Sources**: 原始 bag 图像、同次回放 10/200 Hz odom、逐帧彩色 PCD、完整 T_wc、SIFT 对应、源码时间链。
- **progress_status**: complete
- **Conclusions**: H1/H5 排除为主要原因；H2 排除；H3 确认；H4 无证据支持为主要原因但未做逐点时间残差分层。
