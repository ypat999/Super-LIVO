# Super-LIVO 方案 E 全路线建设 - 实施计划

> 实施顺序遵循依赖关系。每个任务都必须带测试和证据；真实数据收益不作为代码任务完成的唯一前提，但不得把未运行标成通过。

## 最终状态（2026-12-18，方案 E 放弃/封存）

- **决定**：方案 E 停止推进并记为 **ABANDONED（放弃并封存）**；R3 保持 `blocked`，所有负结果与 blocked 口径沿用历史记录。不再新增 E 算法实验；一页式交接摘要、放弃原因、交付物与复现入口见 [`solution_e_high_precision_mapping/CLOSURE_20261218.md`](../../../solution_e_high_precision_mapping/CLOSURE_20261218.md)。以下 r525 及更早内容为历史实验日志。
- **最终全量彩色 PCD（Bright，r527_bright_full_colored）**：`e_mapping reconstruct` 全量参数 `--start 0 --duration 0 --max-scans 0 --load-images --color`；配置 `solution_e_high_precision_mapping/config/e_bright.yaml`，初始/优化轨迹为 `b_current_20261211/bright_current_full_gate8_r1/{pre,post}.sorted_dedup.tum`（geometry reconstructed from initial/optimized trajectories，非 E 全序列 BA），未改变历史轨迹结论。输入 16,008,000 点 → `maps/colored_map.pcd` **14,738,287 点 / 646 scan / 530,578,596 B**，sha256 `65f61f925bffa2a657b4e291b1abcd7cf4dffb639c4c76ba7f7725cae6b7e96a`；着色 13,828,352、未着色 909,935（668 张去畸变图像，`selection_mode=medoid_conflict`，`candidate_time_window_s=0` 即候选不限时间窗，`occlusion_verified=false`）。同步保留 `initial_geometry.pcd`/`optimized_geometry.pcd`（各 14,738,287 点、471,625,438 B）与 `color_provenance.*`；`same_source_displacement` mean/p95/max `0.0559/0.151/0.371 mm` 仅为重建世界坐标差，不是精度。
- **最终全量彩色 PCD（Retail，color_full_v2pre_a050_r272）**：1355 张去畸变图像；初始与优化轨迹均为 `retail_street_livo_official/retail_street_livo_poses_v2.txt`（无 BA 修正）；几何来源为 `fl2_full_pre_r255/full_v2pre_a050_r271/initial_geometry.pcd` 的保守 0.5 世界位移混合（非严格逐点配准证明）。输入 32,520,000 点 → `maps/colored_map.pcd` **29,408,784 点 / 1351 scan / 1,058,716,488 B**，sha256 `d19bccff583915ed2081817f58857a1dbfc75adfcac814e5f056a5da2e5feb37`；着色 24,290,067（primary 22,502,121 + fill pass 1,788,946）、未着色 5,118,717；`occlusion_verified=false`。`--initial`/`--optimized` 相同，未应用 BA 修正。
- **两份成品 PCD 合同与审计**：字段 `x y z intensity rgb scan_id point_id timestamp`（`SIZE 4 4 4 4 4 4 4 8`、`TYPE F F F F U U U F`、`DATA binary`）；`rgb_voxel_size=0`、`voxel_downsample=0`、`spatial_dedup=false`、`keep_duplicate_source_points=true`、`points_removed_by_audit=0`；非有限 XYZ 0、唯一源键数=点数、重复源键 0（Bright/Retail 各自 `colored_map_audit.json`）。Retail 轨迹时间覆盖 1.0（interpolated 29,388,711 / endpoint_extrapolated 20,046 / exact 27 / gap 0），均明确为时间查询覆盖而非精度。
- **彩色显示修复（r527 后最后代码提交 `c01bc0c`）**：`optimized_deskew.cpp` 将打包 `rgb` 从错误声明 `TYPE F` 改为 `TYPE U` 并直接写 uint32 打包位；`test_reconstruction.cpp` 增头部断言；Release 重建后 CTest **19/19**。两份成品只修补 PCD 头部类型字母（payload 字节未动，不涉及点编辑、降采样或去重），修补后重新生成审计 JSON 且上面 sha256 为修补后值。修复前 CloudCompare 因类型错误只显示 intensity 标量梯度；修复后应识别 RGB。
- **配置坑（留存）**：Retail 必须用 `super_livo_mapping_e/config/retail_fl2_calibrated.yaml`（或显式 `--calibration .../retail/reference/retail_calibration_640x512.yaml`）；`config/e_retail.yaml` 指向 ROS 包装格式 `camera_pinhole.yaml` 且尺寸不符会报 camera intrinsics invalid。必须同时 source `/opt/ros/humble/setup.bash` 与 `/home/ywj/git/Super-LIVO/install/setup.bash`；`e_mapping reconstruct` 默认 `--max-scans 15`、`--duration 20`，全量必须显式置 0。
- **清理与封存**：2026-12-17 清理中间 run PCD 与旧日志回收 50.11 GB（保留 A 四产品、retail r272 colored_map、NTU r525 证据 PCD 及本次 Bright/Retail 成品）；r526_bright_full_colored 失败/截断产物及重跑 retail r527 目录已删。文档状态：`solution_e_high_precision_mapping/README.md` 顶部、`IMPLEMENTATION_STATUS_20261214.md`、`spec.md`、本文件与 `review.md` 均已标注放弃/封存；`CLOSURE_20261218.md` 为交接入口。R3 仍 `blocked`，不得将 PCD 合规、着色率、重建位移或自洽 cost 下降表述为精度通过。

## r525 历史状态（2026-12-17；以下为封存前实验日志）

- **r525 全新完整建图 + 全量 PCD**：当前 HEAD（`ef45bba`）Release 重建后跑 `r525_e_geometry_60_68_pcd`（`eee_03` 60–68、9 最近 KF、30 迭代、`--tum-lidar-origin`、无视觉/无 FL2 参考），LiDAR 观测 1,016、KF 9/9、`ok=1`，cost **46.5379 → 43.3401**，与 r473 冻结基线逐值一致（可复现基线，非新调参）。
- **PCD 产出与合同**：`initial_geometry.pcd`/`optimized_geometry.pcd` 各 **41,943,292 B、1,310,720 行、80 个 scan**，字段 `x y z intensity scan_id point_id timestamp`、`DATA binary`；`split.rgb_voxel_size=0`、`voxel_downsample=0`、`spatial_dedup=false`、`keep_duplicate_source_points=true`、审计删除 0 点，未做体素化/空间去重。
- **全量审计通过**（`r525_pcd_full_row_audit.json`）：XYZ 全有限、唯一源键 1,310,720、重复键 0；initial/optimized 逐行 `scan_id/point_id/timestamp` 完全一致；点时间覆盖率 1.0（插值全部、gap/越界 0）。位移 mean/median/p95/max **16.94/12.95/43.65/205.76 mm**，>5 cm 占 2.84%，仅表示两次重建世界坐标变化。
- **轨迹结果**（72 状态窗口）：零偏移 initial **6.3863 cm** → optimized **6.5994 cm**（shared 6.6177）；`−0.08 s` 敏感性 **2.4485 → 2.6868 cm**（shared 2.7337）；区间旋转 RPE（0.1 s、IMU 64/64）median/RMS/P90 initial **0.2844°/0.6273°/0.9887°** → optimized **0.2842°/0.6263°/0.9922°**，`gate_passed=false`。只证明可完整建图与 PCD 合规，不构成精度通过。
- **r525 验证/证据**：`py_compile` 与 CTest **19/19**；证据 `ntu/evaluation/r525_e_geometry_60_68_pcd.stdout.log`、`r525_pcd_full_row_audit.json`、`r525_e_geometry_60_68_zero_prism.json`、`r525_e_geometry_60_68_m080_prism.json`。
- **R3 仍 blocked**；未改变默认算法/配置/外参/时间，无逐窗调参。大扰动/多圈重访偏移、跨数据集 benchmark 矩阵、RSS/延迟/落盘门禁仍未接入。

### r524 历史状态

- **r524 地图分层与高频旋转诊断**：新增只读采样脚本 `diagnose_map_layers.py`：kNN 局部平面厚度、迭代 RANSAC 平面带 1 cm 直方图显著峰间距 `sep_cm`、轨迹 3-tap `hf_theta`（`0.5*||log(R_k^T R_{k+1})-log(R_{k-1}^T R_k)||` 度）；输入不修改、禁止覆盖输入，明确为采样/几何一致性诊断而非精度验收。
- **r524 真实 r520 60–68 窗口**（PCD 1,310,720 行、采样 150k、seed 524；轨迹按 `run_context` 窗口过滤至 72 状态/70 hf）：局部厚度 initial p50/p90/p95 **23.11/133.44/205.75 mm**、>5cm 30.85%；optimized **25.43/139.25/208.68 mm**、>5cm 33.13%，略恶化。RANSAC 平面 initial 4 个（3 多峰，`sep_cm` 4–22 cm），optimized 2 个（1 多峰，`sep_cm` 4–12 cm）；真实场景含杂物/非平面，峰数下降不能当改善。`hf_theta` initial median/P90/RMS/max **0.1913°/1.0094°/0.5644°/1.7912°**，optimized **0.1920°/1.0168°/0.5652°/1.7983°**，略增，未显示旋转改善。全段 dense TUM 1,653 状态不得当作窗口结果。
- **r524 验证**：`test_map_layer_diagnostics.py` 5 tests，Release 重建后 CTest **19/19**，`py_compile` 通过；证据 `ntu/evaluation/r524_map_layer_diagnostics.json`、`r524_ctest.log`、`r524_map_layer_tests.log`。
- **r524 未覆盖**：大扰动/多圈重访偏移诊断、跨数据集 benchmark 矩阵、RSS/延迟/落盘完整性门禁仍待接入，当前无真实测量，不得标记通过；R3 仍 **blocked**，不改变默认算法与配置，不产生新 PCD。
- **r523 评估升级**：`inspect_bag.py` 审计真实 eee_03 全 bag：`/imu/imu` 70,475 条解码、header 最大间隔 16.77 ms（阈值 50 ms，超限 0）、逆序 0、无效 stamp 0；`/os1_cloud_node1/points` 1,814 条、逆序 0、超限 0。QoS offered 为空且未提供 requested profile，记 `not_checked`，不等价完整 QoS 验收（`r522_eee03_bag_continuity_qos.json`）。
- **r523 旋转区间 RPE**：`evaluate_ntu_prism.py` 新增窗口级旋转区间 RPE（0.1 s baseline、IMU 陀螺积分参考、gap >0.05 s 拒绝整段），输出 median/RMS/P90 与 yaw；旋转使用窗口内全部 dense TUM 状态。60–68 零偏移 72 状态/64 pairs：位置 `n=72` initial 6.3863→optimized 6.5994 cm（shared 6.6177）；rotation initial median/RMS/P90 **0.2844°/0.6273°/0.9887°**→**0.2842°/0.6263°/0.9922°**，yaw **0.0429°/0.1352°/0.1940°**→**0.0475°/0.1350°/0.2000°**；IMU 64/64 ok。`−0.08 s` GT 查询仅作用于位置（`n=70`，2.4485→2.6868 cm），旋转值不变；`r522_r473_initial_rot01.json` 为全段 1,376 状态诊断，不能当窗口结果。
- **r523 FL2 对照旋转口径**：r518 optimized 位置 5.8273 cm、rotation **0.2928°/0.6237°/0.9670°**；r520 位置 6.7530 cm、rotation **0.2809°/0.6246°/0.9872°**，不能替代位置评价。
- **r523 重复运行聚合防护**：`aggregate_evaluation.py` 仅在 dataset/algorithm_id/config sha/bag/window/protocol/GT shift/paired timestamps/alignment 一致时合并，缺 algorithm_id 隔离为 `unidentified:<run>:<path>`，缺关键 provenance `comparable_group=false`；rotation 按 arm 独立聚合。四份报告为 4 组、每组 run_count=1；12 tests、CTest 18/18（`r523_repeated_distributions.json`）。
- **R3 仍 blocked。** r459–r468 没有找到可稳定采用的 BA 修复：原点转换只改善特定评价口径下的初始轨迹；开启连续 LiDAR BA 后五窗中四窗变差。官方零偏移与固定 `−0.08 s` GT 查询敏感性必须分开报告，不能宣称精度通过或超越 FAST-LIVO2。

### r520 历史状态

- **R3 仍 blocked。** r459–r468 没有找到可稳定采用的 BA 修复：原点转换只改善特定评价口径下的初始轨迹；开启连续 LiDAR BA 后五窗中四窗变差。官方零偏移与固定 `−0.08 s` GT 查询敏感性必须分开报告，不能宣称精度通过或超越 FAST-LIVO2。
- **r460 时间/姿态/杆臂核查**：原始 `/imu/imu` 与 `/os1_cloud_node1/imu` 陀螺角速率范数最佳差约 `−0.004 s`，node1/node2 约 `+0.002 s`，不支持 80 ms 传感器间固定时钟偏差。`−0.08 s` 仍只是非官方敏感性查询偏移。全段自由时移+杆臂拟合可降到约 2.82 cm，但参数由 Leica 拟合且逐窗不稳定，只能作诊断，不能作为独立标定或逐窗调参依据。姿态常值对齐后残差中位约 0.64–1.30°，用 AHRS 姿态替换棱镜杆臂姿态没有稳定改善。官方评价器已逐行核对：无自动时移、scale=1 SE3、GT 括号关联和 `R*b` 杆臂补偿；GT CSV 与 bag 内 Leica 一致。
- **r462–r469 原点与写出语义**：`ntu_eee03_superlio_off_r1.tum` 与 B-Lite `ntu_off_r1/lio.tum` 哈希相同；当前 Super-LIO 源码在 `apply_lidar_imu=false` 时不把原始点变换到 IMU，支持把该轨迹解释为 LiDAR 原点。r477 已重新找到完整历史目录 `b_lite_20261214/full_validation_20261215/runs/ntu_off_r1/`，其中保存 `super_lio.yaml`、`binary_source_sha256.txt`、日志和轨迹；当时 `super_lio.cpp` 哈希为 `6283fdcd…`，不同于当前工作区，且未找到完全匹配的源码/`liblio.so`，因此历史原点结论仍需限定为“由现存配置和当前代码支持”，不能冒充已复核全部历史二进制。`--tum-lidar-origin` 在读入时执行 `T_wi=T_wl*T_il^-1`；r469 代码核查确认 `initial_dense.tum`/`optimized_dense.tum` 始终是 IMU 原点，只有 `*_lidar.tum` 额外写出 LiDAR 原点，r467 评价没有二次转换。eee01 r367 的轨迹原点仍未证实，不套用该结论。
- **r465 初始轨迹原点对照**（实际 r455 评价窗，保留各窗 n）：零偏移下 eee03 五窗使用 `b−t_il` 的 RMSE 为 **3.9037/6.3863/5.1450/3.2378/3.3535 cm**，相对旧杆臂四优一劣；`−0.08 s` 下五窗全部改善为 **1.7565/2.4485/2.3442/1.9205/1.9143 cm**。eee01 60–68 几乎不变（5.5968/5.2393 cm）且原点未知。这些是**初始轨迹评价**，不是 BA 后精度。汇总：`ntu/evaluation/r465_initial_origin_six_window_summary.json`。
- **r463/r466/r467 连续 BA 五窗复验**：均使用 eee03、原 off_r1 TUM、`--tum-lidar-origin`、无视觉/IMU/先验、9 KF/30 次迭代和 `--continuous-lidar`。零偏移 initial→optimized 为 **3.9037→4.0148、6.3863→6.4171、5.1450→5.3391、3.2378→3.1931、3.3535→3.6257 cm**；仅 100–108 改善。`−0.08 s` 敏感性为 **1.7565→1.8719、2.4485→2.6118、2.3442→2.5133、1.9205→1.8803、1.9143→2.2498 cm**，同样仅 100–108 改善。平均增量分别 **+0.1127 cm（约 1.13 mm）**和 **+0.1486 cm（约 1.49 mm）**。r468 事后方向归因没有一致的“修正与 GT 反向”证据，不能据此断言 Jacobian 符号错误。汇总：`r467_origin_ba_five_window_summary.json`。
- **r472 PCD 合同通过**：r463/r466 五组共 6,557,056 行，XYZ 全有限，initial/optimized 逐行 source order 与 `scan_id/point_id/timestamp` 完全一致，轨迹覆盖 100%；`voxel_downsample=0`、`spatial_dedup=false`、审计删除 0 点。汇总：`r472_origin_ba_pcd_audit_summary.json`。r462 是无有效因子的只读诊断，曾因有效性检查返回码 5，只可用于轨迹转换核查，不能作为有效优化实验。
- **r473 最近 KF 对照与残差闭环**：同一 60–68 输入关闭 continuous 后，cost **46.5378619→43.3401463**，零偏移 Leica **6.3863→6.5994 cm**，`−0.08 s` 为 **2.4485→2.6868 cm**；比 continuous 更差，说明问题不是 blend 单独造成。独立 Python 按冻结观测复算初始/最终 Huber cost 与 Ceres 一致到约 `1e-13`，最终 optimized TUM 与 cost 一致；WorldPoseParameterization 为 world-left，自动微分因子未发现符号反转。KF 平移修正约 0.4–28 mm、旋转 ≤0.13°，dense 写回在 KF 处一致；shared 初始 SE3 下 continuous/nearest 也恶化，不是独立对齐自由度造成。
- **r476–r481 时间与杆臂边界**：显式查询 IMU 的标量角运动扫描在五窗均为负偏移，但 r478 同时拟合尺度后发现 LIO 相对转角幅值仅约陀螺积分的 **0.85–0.94**，负偏移可由幅度差污染，不能当作 80 ms 时钟证据。r477 方向匹配显示 header 后第一个 TUM 中位 **+97.24 ms**、前一个 TUM **−6.20 ms**，符合 scan-end 输出而非一帧错位。r481 在 scale=1 SE3 后逐窗拟合棱镜增量均近零（z 增量 <0.3 mm），不再支持继续改棱镜杆臂。r478 当前 LIO 短回放因旧 B-Lite 可执行文件与当前 `liblio.so` 在初始化后段错误而未产生有效轨迹，三次启动失败均不得作为算法结果。
- **r483–r488 新排除项**：r484 严格 parity0/1 均严重恶化（详见 Review），r485 的 6 份 parity/最近 KF PCD 合同全通过；r487 从全量 initial PCD 精确重建冻结平面，曲率均 ≤0.0238 且与残差不相关，不支持混合墙面主因；r488 SciPy 独立对齐复现 Leica RMSE 至 <`2e-15`。外参调用链复核确认 E 的 `T_il` 与 Super-LIO 一致，FAST-LIVO2 setter 内部求逆不要求 E 再求逆。r483 回放因缺失符号失败，无有效轨迹。R3 仍 blocked。
- **r489–r510 结构对照仍未通过**：同 KF 参考平均占比 32%，但排除后零偏移仅改善 0.0033 cm、`−0.08 s` 恶化；SciPy 解析梯度与 Ceres 逐 KF cost/位姿一致，排除求解器/Jacobian。固定旋转只平移仍为 6.5828/2.6870 cm；58–70 s 扩展上下文为 6.2159/2.3931 cm（仅单窗约 1.7 mm 改善，不能采用），前后 scans 只建图为 6.3047/2.4572 cm；跨 parity 独立参考为 7.7238–8.8756/5.2768–5.6661 cm。新增开关默认 false，CTest 17/17；r510 的 4 个 fresh run PCD 全量审计通过，r506 A/A 四条 TUM 与 cost 逐值一致。R3 仍 blocked，详见 Review。
- **r512–r515 复验仍未通过**：r512 在 r473 同原点冻结输入上打开现有 IMU，8 个区间有效，cost **403.8725→105.8877**；零偏移 **6.3863→6.0369 cm independent / 6.1465 shared**，`−0.08 s` **2.4485→2.6856 / 2.9381 cm**，口径相反，不采用。r513/r514 统一 nearest KF 后，五窗扩展上下文相对同因子基线 40/60/80/100 改善、120 恶化；相对原始 Super-LIO 初值，context 零偏移平均 **+0.0017 cm**、仅 2/5 改善，`−0.08 s` 平均 **+0.0553 cm**、仅 1/5 改善。8 个 fresh run 的全量 PCD 审计通过。R3 仍 blocked，详见 Review。
- **r516–r520 独立 FL2 参考地图未通过**：生成完整 1,810 行 FL2 LIO-only eee03 轨迹，其自身零偏移局部配对 RMSE 为 **1.56–2.00 cm**，但 `−0.08 s` 为 **2.06–4.69 cm**，时间语义不同。新增默认关闭的 `--reference-trajectory`，仅以 9 个 query KF 位置做 scale-1 SE3 对齐、不使用 Leica，query 轨迹仍为 Super-LIO。r518 有效 residual 降至 **405**，零偏移 **5.8273/6.0553 cm**，`−0.08 s` 恶化至 **4.0726/4.3901 cm**；r519 全序列角速度估计无跨窗稳定时移，采用唯一全局 `+0.0265896 s` 后 r520 进一步恶化为零偏移 **6.7530/7.5141 cm**、`−0.08 s` **4.4936/5.6089 cm**。两次全量 PCD 审计通过，CTest **17/17**。该分支停止，R3 仍 blocked，详见 Review。
- **清理引用副作用**：r471 扫描发现 **168 份历史 JSON、630 处路径字符串**仍引用被删 PCD；这些报告数值和审计结论保留，但对应 payload 已不可直接打开。清单：`retail/evaluation/r471_deleted_pcd_reference_audit.json`。
- **验证（r521）**：加载 ROS Humble 与 E install 后 Release **CTest 17/17 通过**，日志 `evaluation/r521_ctest.log`。直接未 source ROS 的一次运行曾有 12 个 C++ 测试因 `ament_cmake_test` 缺失而失败，属于环境问题，不计作代码回归。
- **r459–r470 清理**：r459 仅生成 dry-run；r470 重新扫描全部 `*sha256.json`，保护清单点名资产、关键交付、evaluation/reference/frozen 和 r453 之后 PCD，再按显式清单实际删除 **330 个旧几何 PCD 与 231 个普通控制台日志**，释放 **21,854,650,442 B（约 20.35 GiB）**。删除后 `/dev/sdc` 可用约 91 GB。r457 的 35 项 `assets` 全部存在，r164/r271/r272 关键 PCD 存在。计划、结果和未删除原因分别见 `retail/evaluation/r470_cleanup_plan.json`、`r470_cleanup_result.json`。**历史数值 JSON/CSV/轨迹/provenance 保留，但被删旧 PCD 不能再直接做 payload 复查；需要时必须由原始 bag/冻结输入和对应版本重跑。**这不改变原报告当时的审计结论，也不是新的重建。
- r458 为源码归档检查点：提交 `f24a933`、分支 `e-full-mapping-20261217`，仅包含 E 相关源码/配置/测试/规格与调试记录。r457 证据清单保持原样，不回写其中文档哈希；后续新清单另行生成。

### r456 历史状态

- r429–r431：修正 Essential 相对旋转比较方向后，图像对时间最优值为 −0.15…+0.12 s，不一致；前半段拟合的 5.34° 手眼修正只把后半段平均旋转差 2.73°→2.49°，部分对变差，未改外参。r430/r433 实现默认关闭的 `plane_neighborhood_voxels`、KNN `plane_neighbors`（仅多体素模式）和独立 `plane_min_range_m`；修复此前 `po.voxel_size` 未显式设置的问题，新增 `test_local_plane_map`，**CTest 16/16**、Diagnostics 0。
- r430 全邻域合并拟合使观测 889→115,020，但后段 KF 漂移 17–21 cm、Leica 8.18 cm，已否定“越多越好”。r433 改为查询点 KNN=20，并首次实现严格扫描隔离：训练奇偶以外的扫描不进入参考地图、不进入 Ceres，仅保留 `train=false` 评价。两组未见扫描点面残差均小幅下降；零 GT 时移 Leica 仍为 5.735/5.921 cm。长窗口 r434（20 s、21 KF）为 6.415→6.607 cm，亦未通过。
- r436/r438/r443–r445：六个窗口的独立 IMU 相对旋转扫描均为负偏移，中位约 −0.08 s；全段 Leica 时间曲线也在 −0.13 s 附近最好，但官方 NTU 评测没有该补偿，物理归属仍未证明。新增 `evaluate_ntu_prism.py --gt-time-shift-s`，默认 0 保持官方协议，非零明确标记为**非官方固定 GT 查询敏感性**。仅把 GT 查询固定为 −0.08 s、不改轨迹/关联时，六组连续 LiDAR 全部改善：40–48 2.579→2.256、60–68 3.522→3.428、80–88 3.369→3.168、100–108 4.055→3.202、120–128 3.638→3.502、eee01 5.275→5.187 cm；shared 也均改善。r433 两组为 3.522→3.288/3.449 cm。该结果**不能替代或抹掉零偏移官方结果**，也不是 E 从零独立 ATE。
- 同一 −0.08 s 口径下，视觉 LVI 60–68/80–88/100–108 仍恶化至 6.106/4.026/4.739 cm，纯视觉 11.632 cm，IMU r419 4.173 cm；这些模块继续禁用。直接把 TUM 时间戳整体 −0.08 s 后重新关联/优化的 r439/r440 并未复现“只改 GT 查询”的收益，说明不能把评价时移当成已证实的传感器时钟修复。
- r442 端点固定对照：修正快照写回错误后，固定末 KF 使末端位移归零，60–68 连续结果在 −0.08 s 口径为 3.434 cm（与 3.428 近似），不是主要根因。
- r446 图像 `image_offset_s=+0.10` 被否定：60–68/80–88 Leica 为 6.454/7.569 cm；80–88 留出重投影 3.781→4.074 px，不能采用。r448/r449 额外测试仅替换姿态、保留时间标签的滞后/提前改写（不是整行时基平移的完全等价实现），初值为 9.401/3.431 cm，优化后为 9.574/6.039 cm；不能据此否定 r439 的整行 −0.08 s 时基实验。r451 初值先验 0.10/0.02 m 使末 KF 漂移受控，但 −0.08 s 口径为 3.436/3.470 cm，不优于无先验 3.428，不采用。
- 最终 **CTest 17/17**（新增 `test_ntu_prism.py`），Diagnostics 0；r447 与 r382 的 initial/optimized KF/dense 四条 TUM SHA-256 完全一致。r450 审计 12 个新 fresh run：1,212,560–1,327,104 点、source exact、覆盖 100%、`voxel_downsample=0`、`rgb_voxel_size=0`、`spatial_dedup=false`、删除点数 0；r442/r447 仅为冻结数值回放，不冒充新 PCD 重建。
- r453–r456：在真正整体平移 −0.08 s 的 TUM 上重新关联后，末 KF 固定为 4.300 cm，0.10/0.02 m 先验为 3.771/3.493 cm；0.02 m 能把各 KF 修正限制在约 1 cm 内。已将 `initial_pose_prior_sigma_m` / `--initial-pose-prior-sigma` 做成默认关闭、冻结可往返的实验参数，CTest **17/17**。固定 0.02 m 跨六窗复验为 **4 优 2 劣**：40–48 +0.112、60–68 −0.029、80–88 +0.030、100–108 −0.090、120–128 −0.056、eee01 −0.021 cm；平均 independent 增量 **−0.0091 cm**、shared **−0.0003 cm**，不是稳定收益，不默认采用。六个 fresh run 的 PCD 均 source exact、覆盖 100%、无降采样/去重。Super-LIO 源码的状态时间来自 `current_time_` 且传播截到 `lidar.end_time`，不能简单认定 TUM 错标 scan-start；−0.08 s 的物理来源仍未证实。
- **R3 仍 blocked**：尚无可宣称的官方协议稳定精度通过、视觉/IMU 收益或默认配置变更。下一步必须查清 −0.08 s 的物理来源并在官方/预留协议上验证，完成跨窗口重复与严格未见扫描；证据见 `ntu/evaluation/r436_window_imu_time.json`、`r444_fixed_gt_m080_six_window_summary.json`、`r445_all_r381_r423_m080_sensitivity.json`、`r450_new_r429_r449_pcd_audit_summary.json`、`r455_prior020_six_window_summary.json`。

## r427 历史状态（2026-12-16）

- r424–r427：全段 IMU 相对旋转时间扫描仅显示宽缓且随时间段变化的 −0.05…−0.08 s 最优区，未据此改时钟。新增 `--min-lidar-kf-obs` 低覆盖 KF 固定位姿；scan 奇偶留出阈值 25 为 5.441/6.884 cm，阈值 30 为 5.363/5.800 cm（初值 5.595），odd 仍恶化，泛化未通过、默认关闭。CTest 15/15。详见 review.md r381–r423 与 r424–r427 追加段。

## r422 历史状态

- r381–r422：定位到 LiDAR 观测“最近 KF 刚性绑定”与最终 dense 轨迹按时间插值修正不一致（889 点 dt 中位 0.246 s、max 0.540 s，预测点差 mean 5.96 mm/P95 26.8 mm）。新增默认关闭的 `continuous_lidar_correction` 与 `--continuous-lidar`、两个因子/优化回归；同一 r379 冻结集上最近 KF 为 5.7959 cm、连续修正为 5.5393 cm。eee_03 40–48/60–68/80–88/100–108/120–128 与 eee_01 60–68 六组初值→连续 LiDAR-only independent Leica 全部小幅改善（平均约 −2.75 mm），shared 也均改善；r382/r390 四条轨迹 SHA-256 完全一致，PCD 全量 source exact/覆盖 100%。**但这不是最终通过**：scan 奇偶留出为 4.920/7.644 cm（不稳定），地图重迭代第 3 轮恶化至 5.754 cm，官方 −0.1 s LiDAR 偏移组合为 5.766 cm，故不默认启用、不回写外参/时间。
- 视觉仍未解决：LVI/视觉-only 均明显恶化；min-train=3/4、freeze-landmarks、KF 观测门禁 30 均无效。发现后段 KF6/7/8 仅 13/13/9 个 accepted 训练观测，三角化拒绝 517/531/435；DLT 初值误差 KF0–1 中位 0.95 px、KF5–6 2.93 px、KF6–7 有 357/401 负深度，KF7–8 中位 6.52 px；不是 KLT 缺图（每 KF 约 600 tracks）或 reference-error 拒绝。新增 per-KF 跟踪/三角化/参考拒绝诊断，并修复 fresh-bag `--min-train-observations` 原先未生效的问题。
- IMU：修复运动段用 0.5 s 比力均值估重力（现增加静止 std 门控，失败回退 `(0,0,-9.81)`）及 `--no-visual` 首速度为 0（现所有路径由 KF 差分初始化）。r419 仍恶化至 6.253 cm，IMU 继续禁用。新增 `--min-visual-kf-obs` 仅跳过观测不足 KF 的视觉因子，默认 0；r418 为 7.169 cm，未解决前 6 KF 的系统不一致。Release CTest **15/15** 持续通过。

## r380 历史状态

- r376–r380 修复 LiDAR Huber 核单位错误（此前把米制残差按 0.05 归一化系数截断，等价约 1 mm 阈值），新增回归测试；r377 LVI 相对 r376 改善但仍差于初值，r378 LiDAR-only 降低局部点面残差但独立 Leica 仍恶化，r379 LiDAR+IMU（新 Huber，保存冻结 BaInput）cost 下降但点面残差与独立 Leica 均恶化。修复 `--no-visual` 时 `validity.json` 对 null reprojection 指标访问导致尾部崩溃的问题，r379 已验证正常退出并写出 validity。最终 Release **CTest 15/15** 通过。**R3 仍 blocked**；汇总 `ntu/evaluation/r380_ntu_huberfix_ablation_summary.json`，证据哈希 `retail/evaluation/r380_final_evidence_sha256.json`（旧 r164/r271/r272 及 r374 重核未变），非破坏性清点 `retail/evaluation/r380_non_destructive_inventory.json`。
- Release 构建通过，**CTest 15/15**，GetDiagnostics 0；新增在线 metric-depth 关联、RTK 控制点评价、run manifest、协方差/validity 测试。
- AC-2 已完成真正的 Bright **全 bag 667/667 scans** 两次读取比对：451,210,913 B manifest、传感器统计、时间审计和帧关联均逐字节一致。见 `bright/evaluation/r371_bright_all_determinism.json`。r371 早期 15 帧/200 帧报告仅为窗口审计，不得称为全 bag。
- AC-13 的新 run 已保存完整 argv、实际 mapping/calibration/extrinsic 快照、输入 TUM/冻结文件哈希、可执行文件 SHA-256、Git HEAD/分支及 E 范围 porcelain；`validity.json` 汇总求解、协方差、深度因子、holdout 和“精度未验收”。历史 run 未被回写。
- 阶段四的 r340 PGO 后全段重去畸变及 29,400,720 行全量审计完成；阶段五的无降采样 PCD/颜色溯源/按需表面链路完成。阶段六已实际执行 NTU eee_03/eee_01、RTK seq2、回环留出、合成链和重复验证，但 **R3 仍 blocked**：所有 tested NTU independent Leica RMSE 均恶化，RTK 窗口内两个控制点也轻微恶化，回环 leave-one-out 无泛化改善，IMU r363 严重发散。
- 因此：**工程链路与验证执行不等于六阶段精度验收完成**。压缩图像 LVI、时间/外参独立 holdout、可用 IMU、真实光度、更多独立回环与表面/地图质量验收仍未满足；不得宣称高精度生产可用、独立 ATE 改善或超越 FAST-LIVO2。

## 历史进度总结（2026-12-14，第四轮广域排查后）

**一句话结论**：方案 E 的独立 ROS 2 包、数据读取、标定/时间适配、SE3 轨迹、LiDAR 点面 BA、视觉三角化与重投影 BA、IMU 因子、PCD 导出链路已经可运行，6/6 CTest 可执行文件通过；但真实 Bright 数据上的视觉留出泛化、IMU 初始化、全段 E BA、遮挡正确的彩色融合和独立精度验收尚未完成。**目前没有可验证的默认精度提升，不得宣称 ATE 改善或超越 FAST-LIVO2，也未进入正式 R3。**

### 任务状态总览

按本文件当前状态，16 个 Task 中：

- **标记 completed（7 个）**：Task 1–6、Task 11。表示相应代码任务和已有测试/导出链路完成，不等于全路线最终验收。
- **in_progress（2 个）**：Task 7（多帧视觉几何与重投影 BA）、Task 13（实验、归档、评价与对比工具）。
- **pending（7 个）**：Task 8（光度 BA）、Task 9（时空/外参精化）、Task 10（回环/全局图）、Task 12（完整彩色/Surfel/网格）、Task 14（合成端到端与扰动恢复）、Task 15（Bright/Retail 端到端验证）、Task 16（全量交付审计）。
- `review.md` 尚未更新为通过结论，正式 R3 未启动；未提交 git，未修改 A/B/C/D 生产算法，未链接 `super_lio`。

### 已完成并验证的成果

1. **独立工程与基础算法链路**
   - 建立 `super_livo_mapping_e`、`e_mapping`、配置/launch/scripts/tests 和独立安装前缀。
   - 完成 SE3/SO3、TUM 读写与插值、IMU 预积分、局部平面地图、LiDAR 点面因子、视觉跟踪/三角化/重投影 BA、轨迹修正传播和重新去畸变。
   - 支持 Bright Livox/IMU/Image bag 读取、逐点时间、关联诊断、run_context 和实验结果导出。

2. **本轮新增的可复现实验与诊断能力**
   - 接通 `--tum-lidar-origin` 的 optimize/reconstruct 解析；底层可执行 `T_wi=T_wl*T_il^-1`，默认仍按 IMU-origin 读取。
   - 新增可选 `--keyframe-times` 与 `--holdout-times`，用于固定关键帧和评价帧；默认选帧、吸附和 holdout 抽帧逻辑不变。
   - 新增/完善 `keyframe_selection`、`lidar_association.json`、`lidar_time_assignment.json`、逐 IMU 区间状态和实际 Ceres 残差块/梯度报告。
   - 新增 `lidar_sigma_scale`，避免把旧 `lidar_sigma_m: 0.02` 误解释为无量纲权重尺度；旧键仅保留解析，不参与求解。
   - 固定全部位姿时，Ceres 不再加入仅依赖位姿的常数 LiDAR 块和弱位姿先验；关联观测数仍完整保留，IMU 块因仍可优化速度/bias 而不跳过。
   - 新增 `FixedPosesIgnoreConstantLidarCostForConvergence` 等回归；最终 **6/6 CTest 通过、GCC 构建无错误、已安装到 E 独立前缀**。

3. **PCD 输出契约**
   - 当前 E 输出保持 `rgb_voxel_size=0`、`voxel_downsample=0`、`spatial_dedup=false`，保留跨帧重复源点。
   - 本轮 r59/r60/r65/r66/r68/r70/r74/r75/r76 的 initial/optimized PCD 均直接解析检查了二进制 payload 长度和抽样有限 XYZ。
   - IMU 补跑 `imu_lidar12_pcd_r76` 已输出 initial/optimized 各 **2,060,152 点**，不再只有“禁用 PCD 的诊断运行”。

### 关键真实数据实验

统一旧窗口为 `--start 10 --duration 12 --max-scans 0`。以下均为**重投影一致性，不是独立真值精度或 ATE**。

| 实验 | 设置 | 结果与限制 |
|---|---|---|
| r59 / r75 | FL2-pre，严格相同 r23 6 KF；默认因子 | 257 训练、416 留出；训练 `1.7274→0.6977 px`，留出 `9.0023→8.8839 px`。r75 与 r59/r54 默认 A/A 一致。 |
| r60 | FL2-VIO，相同 6 KF | 876 训练、1591 留出；训练 `0.8956→0.7663 px`，留出 `1.3758→1.4573 px`。样本集与 r59 不同，不能直接比较总体均值。 |
| r65 / r66 | FL2-pre，12 / 21 KF | 增加 KF 未显示泛化收益。冻结 r23 初始地标和 337 个共同非 KF holdout，初始 RMSE `8.5871 px`；优化轨迹-only 分别为 `9.4947/10.2284 px`，r59 为 `10.7221 px`。该指标不包括地标优化。 |
| r68 | FL2-pre，相同 6 KF，`--no-lidar` | 416 条留出 `9.0023→8.9804 px`，没有实质改善；不支持“LiDAR 权重单独拉偏位姿”。 |
| r70 | 稠密视觉诊断，91 个请求图像状态、固定 10 个评价帧 | 实际 81 个视觉 KF、8263 训练观测；30 次迭代未收敛、最终梯度约 `50407`，79 次轨迹查询失败。留出 `9.0168→8.6206 px`（859 有效观测），位姿-only 恶化至 `11.515 px`。**不能作为稠密 BA 改善证据。** |
| r61 | 同配置短回放并录 `image_state_odom` | 99 个共同图像时刻，`image_state-pre@同刻` 平移差 median/P95 仅 `0.0359/0.137 mm`，旋转差 median/P95 约 `0.000449/0.001317°`；冻结 r23 416 点交叉投影也未改善（pre `9.321`、image-state `9.309`，base20 `9.002 px`）。 |
| r74 | FL2-VIO，固定全部位姿、只优化地标 | 排除 704,607 个常数 LiDAR 求解块；训练初始已约 `0.8956 px`，地标位移中位约 `0.274 mm`，留出几乎不变。不能把真实数据的小幅变化简单归因于常数成本。 |
| r76 | FL2-pre，r52 类 IMU+LiDAR、视觉关闭诊断 | 5/5 IMU 区间成功、5 个 IMU 残差、LiDAR 536,560、PCD 各 2,060,152；最终梯度约 `585`，速度/bias/重力初始化仍未验证。 |

其他已关闭或收窄的假设：

- 逐帧最佳时间平移量不统一（约 0 至更早 60 ms），不支持直接修改全局图像时间偏移。
- `factor_trace.dt_image_ms` 是被消费因子时间相对 host 的差，`-100/-300 ms` 不代表相机时钟偏差。
- TUM 无重复时间戳；留出图像时间基本与轨迹锚点重合，主要问题不是简单插值。
- FL2 的 `Pci=Rcl*Pli+Pcl` 与 E 的 `T_ic=T_il*T_cl^-1` 在外参语义上等价；`Pli=-Ril^T*t_il`。
- Bright 使用全局快门，rolling shutter 关闭；内参和畸变来源一致。PnP 修正转到 IMU 本体系后方向仍不一致，不支持固定杆臂错误。
- 区域和跟踪年龄统计未显示单一边缘区域或长轨迹是主要误差来源；此前去畸变 A/B 也无收益。

### 全段彩色 PCD 的当前定位

- **r29**：`e09_reconstruction/full64_color_r29/maps/colored_map.pcd`，**14,738,287 点**；RGB 非零 10,681,583、零值 4,056,704。使用约 64.7 s、640 位姿的外部 **FL2 split `d_b` pre/post-visual** 轨迹。
- **r38**：实际目录为 `e09_reconstruction/e09_reconstruction/full64_fl2vio_color_r38/maps/colored_map.pcd`，**15,791,396 点**；RGB 非零 10,884,815、零值 4,906,581。使用完整窗口的外部 FL2-VIO 轨迹。
- 两者均无体素降采样/空间去重，并通过 PCD payload 校验；但都**不是 E 全段 BA，也不是全部 Bag 点的无缺失重建**，且没有深度缓冲/几何遮挡检查，不能作为最终验收地图。
- r37 只覆盖默认短窗口（216,948 点），r26/r28 为中止尝试，均不得引用为全段结果。

**轨迹来源更正**：此前文字把 r23/r59/r56 和 r29 使用的 `b_text_sharp/base20`、`b_current_full_gate8` 称为“Super-LIO”。经 `initial_tum` 与 manifest 核实，它们均为 **FL2 split 的 `/lio/fl2/pre_visual_odom`（及 post）轨迹，不是独立 Super-LIO**。本轮未确认可用的独立 Super-LIO TUM，因此相关视觉差异结论不得外推到独立 Super-LIO。

### 当前主要问题与风险

1. **尚无精度收益证据**：训练重投影下降不等于留出泛化或轨迹/地图精度提升；没有独立真值 ATE，也没有 Sim(3) 自由尺度比较。
2. **FL2-pre 的非训练视觉时刻一致性差**：独立 PnP 可用同批三维点把多数帧拟合到约 0.4–1.1 px，但外部轨迹投影为数至二十余像素；稀疏 BA 的位姿修正没有稳定解决该问题。
3. **评价样本存在选择偏差**：不同轨迹会产生不同三角化地标和有效 holdout。总体 RMSE 只能在相同有效观测键上比较；冻结点/共同 mask 结果与程序 overall optimized 必须分开表述。
4. **稠密 BA 尚不稳定**：r70 未收敛、存在轨迹缺口和查询失败，不能据此认定“图像状态越密越好”。
5. **IMU 只验证了区间可加入优化**：首状态速度/bias、重力方向与初始化、噪声和可观性尚未独立验证，不能宣称 IMU 状态估计正确。
6. **全段能力仍不完整**：尚未完成全段 E BA、回环/全局图、光度 BA、时空外参精化、RTK/真值接入、合成扰动恢复和 Bright/Retail 全量验收。
7. **彩色地图尚非最终成品**：缺少遮挡检查、未着色原因统计、Surfel/网格和完整质量评价。

### 当前研发方向与近期里程碑（2026-12-14 用户确认）

**方向调整**：暂停以增加算法模块和完成任务清单为主，进入**核心算法验证与误差归因阶段**。目标不是堆叠一个功能齐全的 LIVO 工程，而是证明多传感器联合优化确实改善轨迹和地图质量。

优先级：

| 优先级 | 工作 | 当前要求 |
|---|---|---|
| P0 | 独立 Super-LIO 轨迹接入与验证 | 先核实轨迹真实来源、原点、时间和覆盖；未取得独立轨迹前，实验只能标注为 FL2-pre/post 或 FL2-VIO，不得混称 Super-LIO。 |
| P0 | 视觉几何误差根因定位 | 解释训练重投影下降但留出不改善、PnP 可拟合而外部轨迹投影不一致的原因；先验证观测、深度、状态时刻和优化模型。 |
| P0 | IMU 初始化与预积分验证 | 用静止段、已知初值和合成数据验证重力、速度、bias、预积分区间及 Jacobian，避免未验证惯性约束污染 BA。 |
| P1 | LiDAR 连续时间约束 | 在基线可信后评估最近 KF 刚性绑定、点云去畸变和逐点时刻的局限；不先验认定它是当前主因。 |
| P1 | 固定观测集下的端到端对比 | 固定 KF、共同观测键、初始地标和评价样本，完成 LiDAR/Visual/IMU 消融、合成扰动恢复及独立参考评价。 |

研发约束：

- **暂缓 Task 8 光度 BA**：几何重投影 BA 尚未证明对留出观测有稳定收益，不新增光度变量和误差源。
- **不得把 FL2-VIO 的表现当作 E 的算法成果**：它只说明 E 观测与不同外部轨迹之间的一致性差异；必须补独立 Super-LIO 初始轨迹的严格对照。
- **暂缓非紧迫的 Task 9/10/12 扩展**：回环、Surfel、网格等不抢占核心几何优化的验证资源；已有 PCD 输出和证据维护继续遵守工作区规则。

建议里程碑（**研发分组，不是现有 Task 编号，也不是正式验收状态**）：

1. **E-R1 核心输入与状态验证**：独立轨迹、标定、时间、IMU 初始化全部通过审计。
2. **E-R2 几何 BA 可信性验证**：固定 KF 和观测集，完成 LiDAR/Visual/IMU 消融、共同样本评价与合成扰动恢复。
3. **E-R3 全段优化与独立评价**：完成全段 BA，接入独立参考，评价轨迹和地图精度。
4. **E-R4 高质量彩色地图**：深度遮挡、多视角颜色融合、Surfel 和可选网格。

### E-R1/E-R2 执行记录（2026-12-14 晚）

- **IMU 单位问题已确认并增加显式配置**：Bright `/livox/imu` 静止比力约 `[-0.012,-0.007,0.992]`，接近 `1 g`，而 E 预积分和重力使用 m/s²。新增 `time.imu_acc_scale`（默认 `1.0`，不静默自动缩放；Bright 诊断显式设 `9.8066`），写入 run_context，并增加 YAML 读取测试。最终仍为 6/6 CTest 通过。此前 r49/r51/r52/r76 的 IMU 结果均使用未换算加速度，不得作为单位正确的惯性验证。
- **初始化窗口问题**：bag 约 851.5–856.5 s 基本静止，`|ω|≈0.005–0.006 rad/s`；r76 首 KF=861.5 s，其后 0.5 s 的平均陀螺约 `[-0.095,0.052,0.256] rad/s`，不是静止初始化。静止段 `R_wi*f_body` 与 +z 夹角约 `0.8°`，运动窗口瞬时估计可偏至 2.7° 以上。r76 的 `g_w=[0.655,-0.289,-9.784]` 不能作为正确重力证据。
- **r83 单位换算后的 IMU+LiDAR 诊断**：5/5 区间成功、5 IMU 残差、LiDAR 536,560；14 次迭代（r76 为 30）、最终梯度约 169（r76 约 585），PCD 各 2,060,152 点。重力向量因归一化不变，速度/bias/噪声与初始化仍未验证；该结果只说明单位修正改变了优化，不说明精度提升。
- **独立 Super-LIO 接入**：A 侧 `lio_a_pipeline.tum` 经代码追踪仍来自 FL2 `LioFrame`，不是独立 Super-LIO，文件头 `source: Super-LIO T_wl` 是遗留注释。已直接运行 `third_party/Super-LIO` 的 `super_lio_node`，`odom_robo` 设单位、Bright `T_il=[0.04165,0.02326,-0.0284]`，只录制 `/lio/odom`。r77 从 bag 8 s 启动，在运动中初始化，IMU Scale≈10.15；r82 的 E 同 KF 仅有 12 地标/24 训练观测/33 holdout 且数百像素误差，属于无效初始化对照，且误用了 `--tum-lidar-origin`（该 `/lio/odom` 在 `odom_robo=I` 时已是 IMU 状态），不能用于评价独立 Super-LIO。r84 改为从 bag 0 s 启动，静止段重力约 `[0.117,0.068,-9.806]`、Scale≈9.887，已生成 236 条有效 `/lio/odom`。r86 按 **IMU-origin**（`odom_robo=I`，不再加 `--tum-lidar-origin`）完成同 6 KF E 对照：217 地标、689 训练、1277 holdout、0 次查询失败；holdout `5.9540→5.8682 px`，轨迹-only `6.2304 px`，PCD 各 2,900,355 点并校验通过。共同观测：与 FL2-pre/FL2-VIO 三路共 330 点上，Super-LIO `6.3161→6.8121`、FL2-pre `6.8532→7.0064`、FL2-VIO `1.9287→2.0653 px`；与 FL2-VIO 的 1275 共同 holdout 上，Super-LIO `5.9508→5.8639`，轨迹-only `6.2266 px`。因此总体小降不能归因于位姿改善，也不是 E 精度收益。r86 逐帧 PnP 多数 0.7–1.3 px，而轨迹投影约 6 px，仍表现为三维点可拟合、外部轨迹在非训练图像时刻不一致。
- **合成扰动恢复基线**：`synthetic/e02_pose_recovery/small_r78` 位置 RMSE `25.556→9.629 mm`，`medium_r79` `102.225→38.514 mm`；均 report_ok、视觉 300/LiDAR 500 残差、480 点 PCD 输出校验通过。该实验使用真值地标/已知平面，只证明当前求解器在理想数据关联和扰动模型下可恢复，不证明真实 Bright 数据的三角化、关联或泛化正确。

### 证据索引

- 逐轮详细实验记录：本文件 Task 7、Task 11、Task 13。
- 结构化对比：`/home/ywj/slam_data/output/e_20261214/bright/e04_geometry_ba/comparison_20261214.json`。
- 冻结点密度评价：同目录 `density_frozen_evaluation_r67.json`。
- 时间扫描/PnP：`fusion12_gate0_aa_r23/evaluation/frame_time_sweep_r58.json`、`frame_pnp_all_landmarks.json`。
- r61 image-state 对照：`/home/ywj/slam_data/output/b_text_sharp_20261212/imagestate_r61/image_state_comparison_r61.json` 与 `cross_projection_r63.json`。

## Task 1: 建立独立 ROS 2 包与统一 SE3/类型
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 创建 `solution_e_high_precision_mapping/super_livo_mapping_e/`、配置、launch、scripts、tests 目录和根级构建忽略规则。
  - 编写 package.xml/CMakeLists.txt，接入 Eigen、OpenCV、Ceres、PCL、yaml-cpp、rosbag2、livox 消息和可选 `super_livo_common`。
  - 定义时间、IMU、点、图像、关键帧、地标、外参、传感器 ID 和结果类型；实现统一 SE3/SO3、扰动与 Ceres 2.0 兼容参数化。
  - 建立 `e_mapping` 主入口及 `audit/optimize/reconstruct/synthetic` 子命令框架。
- **Acceptance Criteria Addressed**: AC-1, AC-3
- **Test Requirements**:
  - `rule` TR-1.1: Release 配置和空算法库构建成功，`e_mapping --help` 返回 0；证据为构建日志。
  - `rule` TR-1.2: SE3 乘法、逆、指数/对数、左右扰动和 Ceres Plus 的数值测试通过；证据为 `test_se3`。
  - `rule` TR-1.3: E 不修改 A/B/D 源码且不链接 `super_lio`；证据为依赖扫描和变更清单。

## Task 2: 标定、时间模型与 TUM/轨迹适配
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 实现 yaml 标定加载、Camera pinhole/畸变模型、`Rcl/Pcl` 与 `T_il/T_ic` 的显式转换、时间偏移和曝光配置。
  - 实现 TUM 读写、位姿原点/外参声明、时间排序、重复时间策略和插值；保留输入轨迹为初值而非测量因子。
  - 实现配置默认值和数据集 profile，未知标定/时间字段必须显式标记。
- **Acceptance Criteria Addressed**: AC-3, AC-13
- **Test Requirements**:
  - `rule` TR-2.1: 外参组合和正反变换测试通过，`T_wc=T_wi*T_ic`、`T_wl=T_wi*T_il` 与配置一致。
  - `rule` TR-2.2: TUM 重复/乱序/缺列/非有限值有确定处理，IMU-origin 与 LiDAR-origin 转换测试通过。
  - `rule` TR-2.3: 默认配置固定所有标定和时间参数；证据为配置加载测试。

## Task 3: 原始 Bag 读取、逐点时间与 E00 审计
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1, Task 2
- **Description**:
  - 在 ROS 适配层顺序读取 rosbag2，支持 Livox CustomMsg、PointCloud2 XYZI/ring/time 常见字段、Imu、Image 和 topic 映射。
  - 保存原始 header、消息序号、timebase、offset_time、点序、强度/线号、图像编码和曝光信息；统一时间但不覆盖原始值。
  - 生成 `data_manifest.json`、`sensor_statistics.json`、`timestamp_audit.csv`、`frame_association.csv` 和标定清单。
  - 提供两次读取摘要对比及异常时间/缺样/重复统计；不使用消息接收时间替代 header。
- **Acceptance Criteria Addressed**: AC-2, AC-14
- **Test Requirements**:
  - `rule` TR-3.1: 合成 CustomMsg/PointCloud2/Image/IMU 解析保留字段和点序，重复读取摘要一致。
  - `rule` TR-3.2: 非递增点时间、重复 header、IMU 缺口和未知图像曝光均有明确审计记录，不发生静默修正。
  - `rule` TR-3.3: Bright Bag 实际审计的 IMU/LiDAR/Camera 计数与 metadata 一致；若 Bag 不可达则记录 BLOCKED/NOT_RUN 而非伪造。

## Task 4: 连续时间轨迹与优化状态查询
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 实现关键帧状态缓冲、SE3 插值、IMU 传播辅助和任意时刻查询；明确区间端点、缺口和外推策略。
  - 使初始轨迹和优化轨迹实现同一接口，支持轨迹版本和更新后缓存失效。
  - 为逐点去畸变和相机投影提供相同时间口径。
- **Acceptance Criteria Addressed**: AC-3, AC-11
- **Test Requirements**:
  - `rule` TR-4.1: 已知匀速/旋转和非匀速合成轨迹在样本时刻及中间时刻的误差在容差内。
  - `rule` TR-4.2: 越界外推、轨迹缺口和时间偏移返回状态/诊断，不返回无标记的静默夹取。
  - `rule` TR-4.3: 更新优化轨迹版本后，旧世界点缓存不能被当作最终结果复用。

## Task 5: IMU 预积分与因子
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2, Task 4
- **Description**:
  - 实现样本缓存、零阶保持积分、协方差、bias Jacobian、一阶修正、重积分和缺样检查。
  - 构建相邻关键帧 IMU 残差及 bias 随机游走残差，统一旋转/速度/位置/bias 扰动。
  - 用合成 IMU 和有限差分验证。
- **Acceptance Criteria Addressed**: AC-4, AC-6
- **Test Requirements**:
  - `rule` TR-5.1: 已知恒定角速度/加速度和静止数据积分符合解析结果，协方差保持有限、半正定。
  - `rule` TR-5.2: 预积分与 IMU 因子各 Jacobian 通过中心差分，bias 一阶修正与重积分策略通过测试。
  - `rule` TR-5.3: 非正 dt、NaN、缺样和超间隔被拒绝或标记，不进入优化。

## Task 6: 局部平面地图、LiDAR 点面因子与 Batch BA
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 4, Task 5
- **Description**:
  - 实现原始扫描临时去畸变、体素邻域 PCA 平面提取/关联、法向和特征值质量、测量方差及留一扫描参考策略。
  - 实现点面 Ceres cost、鲁棒核、平面参数化/固定参考选项和观测统计。
  - 实现关键帧状态布局、首帧规范固定、Ceres Batch 问题构建、cost 历史、因子统计、优化轨迹导出和报告。
  - 先支持合成扫描/平面，再接入真实 Bag 窗口。
- **Acceptance Criteria Addressed**: AC-5, AC-6, AC-13
- **Test Requirements**:
  - `rule` TR-6.1: 点面残差对 pose、点变换和可选平面参数的 Jacobian 通过有限差分；核权重和协方差缩放正确。
  - `rule` TR-6.2: 单扫描和 5–15 帧合成扰动恢复通过，历史关键帧均有可观察修正，首帧保持固定。
  - `rule` TR-6.3: 当前扫描自身贡献的参考点不构成独立约束；外点/退化平面拒绝有计数。
  - `rule` TR-6.4: 输出 initial/perturbed/optimized TUM、cost_history.csv、factor_stats.csv 和 optimization_summary.json。

## Task 7: 多帧视觉几何与重投影 BA
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 6
- **2026-12-14 排查证据**:
  - 关键帧吸附到实际图像时刻并重新查询 dense TUM；新增图像时间、track age、holdout span、像素坐标和三类重投影误差归档。
  - 留出改为每相邻关键帧区间 1/3、2/3 处的非 BA 图像；不参与三角化和优化。它仍不是独立数据集，因为 KLT 使用连续图像且地标来自训练视图。
  - 修复 rgb8/rgba8 转 BGR 后 encoding 未同步的问题；增加可选一次 cv::remap 去畸变，支持 `camera.undistort_images` 和 `--no-undistort`，并接入 optimize/reconstruct。
  - Bright 同窗口有效结果：`visualonly12_undistort_r14` 训练 RMSE 1.727→0.529 px，留出 9.002→9.342 px；`fusion12_undistort_r19` 训练 1.727→0.698 px，留出 9.002→8.883 px（416 个观测），中位留出误差 5.421→6.626 px。不能据此声称泛化精度提升。
  - `visualonly12_rawdist_r17` 为原始畸变+针孔口径；`r12/r13` 为分层前/去畸变前历史结果，不与上述数字混作同一实验。
  - 同关键帧 LiDAR 消融 `lidar_samekf_r21`：与 r19 的 6 个关键帧时间和 536,538 条 LiDAR 残差完全一致。固定 r19 初值 landmarks 时，r21/r19 位姿的留出 RMSE 分别为 10.075/10.937 px（416 点）；r19 优化 landmarks 后为 8.883 px。本轮没有证据表明视觉改善了位姿泛化，误差下降主要与地标更新相关。
  - PnP 临时诊断（`visualonly12_pnp_r16/evaluation/pnp_diagnosis.txt`）多数留出帧内点误差约 0.4–1.1 px，但相对 TUM 相机中心存在约 1–3 cm 差异；需继续核查平移轨迹、深度尺度、外参杆臂及图像时间。
  - 待办：补充畸变投影/光度解析回归、独立留出序列或留帧重跟踪、PnP 位姿差的系统归因和真实重复实验。
- **2026-12-14 第二轮根因排查（未关闭）**:
  - 独立多视角 DLT 与 C++ 初值的最大坐标差约 58.5 µm；官方 `Rcl/Pcl` 为 LiDAR→camera，Bright 外参方向一致。未发现三角化公式或 `T_ic` 方向错误。
  - `r19` 的 126 个地标中，32 个来自关键帧对 `(2,3)`：1 px 噪声下沿首射线深度 sigma 约 0.117–0.175 m、视差约 1.7–2°，BA 后位置变化中位数约 0.615 m；其余 94 个高视差地标 sigma 约 0.012–0.028 m、变化中位数约 0.060 m。相关不等于唯一根因。
  - 实验性深度 sigma 门控已实现并写入 landmark JSON/attachment；排除点保留初值和全部评价，但不生成视觉/光度 BA 因子。`fusion12_geometry_gate10_r22` 排除 32 点/64 条训练观测，视觉残差 257→193；全量留出 RMSE 10.519 px、跨度内 8.481 px，未改善，因此默认阈值保持 `0.0`（关闭），不得作为有效精度修复。
  - 同代码 A/A `fusion12_gate0_aa_r23` 重现 `r19` 的主要指标：训练 0.69770 px、留出 8.88377 px、同源位移 mean 10.123 mm。与历史 `r19` 仍有约 0.95 initial cost 差及 22 条 LiDAR 残差差，具体历史二进制/源码口径尚未追溯；严格新对照使用同代码 run。
  - 固定 `r19` 初值地标和同一 416 观测：高视差 330 点的优化位姿+初值点 RMSE，`r19/r22/r21` 分别约 7.714/7.718/7.339 px；优化点后 `r19/r22` 约 7.007/7.006 px。全量差异主要来自 86 个低视差观测的地标自由度，未证明视觉改善位姿泛化。详见 `r22/evaluation/crossrun_fixed_observations.json`。
  - 修正 `WorldPoseParameterization::ComputeJacobian` 的四元数交叉项符号，使其与世界左乘 `Plus` 一致；新增任意非单位位姿中心差分、零/小/大基线协方差、门控无位姿残差影响、6 相机 12 地标噪声-free BA 恢复测试。`fusion12_posejacfix_r25` 与 `r23` 的 Bright 指标基本逐位相同，故该修复是通用正确性修复，不是当前 Bright 留出问题的已证实根因。
  - `fusion12_time008_r24` 将 image offset 0.10→0.08 后关键帧吸附/跟踪集合改变（snapped 4、LiDAR 547,683、留出 237 且 67 次位姿查询失败），不能作为时间 A/B 或收益证据。官方 `img_cbk` 同样使用 header + `img_time_offset`，`+0.1 s` 口径暂时保留。
  - `r23` 共同有效观测时间扫描在额外约 −0.02 s 有最小值，但逐帧 PnP 修正方向不一致；早期 4 个留出帧误差显著高于末两帧。单一常数杆臂、全局时间偏移或低视差门控均不足以解释全部现象，时间/外参/局部轨迹/KLT 归因仍未关闭。
  - `r22/r23/r25` 均导出全量 initial/optimized PCD 各 2,060,152 点，`rgb_voxel_size=0`、无空间去重；`r25` 同源位移 mean/RMSE 为 10.121/12.836 mm，仍是轨迹修正量而非 ATE。
- **2026-12-14 第三轮广域排查（轨迹源/因子归属，未关闭）**:
  - 只读审计排除了留出泄漏、重复 landmark/stamp/像素键和 `T_ic/T_il` 方向错误；Livox `header + offset_time` 与首点 offset=0、约 0.1 s 扫描时长一致。`queryOrIdentity` 是危险 API，但点面关联前已逐点确认 `kOk`，尚无证据表明静默单位位姿回退影响现有观测。
  - `broad_trajectory_screen_r30.json`、`trajectory_coverage_r33.json`、`hybrid_trajectory_r39.json`：同一 r23 地标/训练观测，换用 FL2 轨迹并重新 DLT 后留出显著下降；交叉替换表明训练三角化轨迹和留出评价轨迹均有贡献，不是单一 KLT 或插值问题。r23 的 8 个留出帧均与 TUM 位姿精确同戳，早期大误差不是跨缺口插值造成。
  - 同代码真实运行：`trajectory_fl2pre_r31` 为 347 个 BA 地标训练观测/589 个留出，初始留出 RMSE 4.856 px；`trajectory_fl2vio_r32` 为 876/1591、初始/优化 1.37578/1.45729 px。**观测集合不同，不能直接与旧 416 点排名**。在完全相同 416 个 r23 留出观测上，r32 初始/优化为 1.7983/1.9266 px；r23 为 9.0023/8.8838 px；共同 257 个训练观测上 r23/r32 优化 RMSE 为 0.6977/0.6631 px。
  - `trajectory_fl2vio_visualonly_r34` 留出 1.37578→1.55596 px（2026-12-15 依据 r34 CSV/JSON 与 `third_pass_summary_r50.json` 更正此前误写的 1.59750；共同 416 点优化值 2.00107 px）；`trajectory_fl2vio_lidaronly_r45` 保留视觉评价但视觉 sigma=1e6、地标不优化，留出→1.66626 px。当前点面约束未显示对视觉泛化的帮助，不能据此宣称激光因子有效，需继续查平面地图/时间归属。
  - `trajectory_fl2vio_fixedlm_r40` 固定初值地标、只优化位姿，留出→1.46319 px；新增 `fix_keyframe_poses=true` 后 `trajectory_fl2vio_fixposes_r43` 固定全部位姿、只优化地标，留出 1.37578→1.37526 px。说明 r32 的小幅留出退化主要来自位姿修正而非地标更新；该开关默认 false，合成测试验证所有位姿严格不变且地标可恢复。
  - `pose_correction_effect_r41.json`：r32 各留出帧相对稠密轨迹修正典型约 0.2–0.5 cm、0.03–0.07°；误差增量与修正量无稳定跨 run 相关，不能把某一帧相关性当根因。`trajectory_fl2vio_kf12_r42` 改为 12 KF 后训练/留出集合改变（2110 BA 观测、4232 留出），不能直接与 6 KF 比较。
  - 同算法 18 条历史 Super-LIO TUM 的一致性差异很大（`many_lio_trajectories_r36.json`），并非补齐 0.1 s 采样即可解释；这些轨迹不是独立真值，不能按留出误差挑最优轨迹并宣称精度。
  - 修正 holdout span 旧口径按每个地标自身训练观测计算的问题，改为全局关键帧时间范围；只影响 inside/outside 分层标签，不影响总体 RMSE。修正无调用者的 `pointToPlaneRmse` 使用未补偿 `p_l` 的潜在数学错误，改为优先 `p_i_reference`。
  - 新增逐扫描平面关联计数和 `lidar_time_assignment.json` 聚合诊断；点面模型仍把扫描绑定到最近 KF（header 距离阈值 0.6 s），优化使用单一 KF 修正，`p_i_reference` 保存初始逐点运动补偿。尚未证明重复补偿，也尚未改成连续时间因子。
  - RTK `construction_seq2` 已有官方评估可运行（FAST-LIVO2 offline SE3 0.091 m 等），但已有轨迹为 base-center ENU、GT 仅 16 个检查点，bag 图像为压缩话题而 E 当前未接 CompressedImage；未完成 IMU/base/ENU 时间与原点转换前不得计算或引用 E 的 ATE。
  - 代码：`fix_keyframe_poses` 配置/上下文/测试、全局 holdout span、诊断输出；6/6 CTest 通过。尚未 install，正式 R3 前仍需同代码 A/A 复核和安装。
  - `lidar_time_assignment.json`：r46 的 66 个扫描中 651,557 条点面关联（point stride=2 后实际 536,560 条残差）；0.05–0.6 s 时间桶 mean|r| 约 5.1–6.6 mm，不随点到 KF 的时间差单调增加，未支持“最近 KF 刚性绑定是当前首要误差”。末尾 5 个零关联扫描为窗口末端非有限点/量程过滤，不是静默位姿回退。
  - `lidar_sigma_m` 原为未使用配置，现接成 adaptive sigma 的尺度乘子，默认 1.0 保持旧行为。r47 同观测 1/5/10/20 倍：全部留出 1.4567/1.4869/1.4869/1.4851 px，共同 416 点优化 1.9266/1.9137/1.9143/1.9222 px，无实质改善；保留默认 1.0。
  - `track_age_error_r48.json`：FL2 VIO 轨迹下 age≤10 初始 RMSE 1.837 px，age 11–30/31–60/>60 约 1.191/1.236/1.306 px；长轨迹没有明显更差，不支持“KLT 漂移随年龄恶化”为主因。评价代码中的 age 是 KLT 内部跟踪年龄，不能直接等同跨 KF 数。
  - 首尾修正传播已核对：`applyKeyframeCorrections` 对首 KF 前/末 KF 后不做外推，保持输入轨迹；r32 outside 405 条误差主要位于未修正的末端区间，排除“端点外推放大误差”假设。
  - IMU：r49 暴露 `runOptimize` 无条件以 `cli.imu=false` 覆盖 YAML 的 `use_imu=true`；改为仅 `--imu` 显式开启时覆盖。r51 首区间 `status=6 requested interval exceeds IMU sample coverage`，其余 4/5 成功；根因是 rosbag 时间过滤删除了 `window_start` 前的 IMU 左端点。新增 `DatasetReadOptions.imu_pre_context_s=0.2`，只扩展 IMU 预读，不扩展扫描/图像/评价窗口。r52 5/5 成功、5 个 IMU 残差，LiDAR 547,683 不变；最终梯度约 479，首状态速度/bias 固定零和重力初值仍需单独验证，不能宣称 IMU 初始化已正确。
  - `fusion12_aa_current_r54` 最新代码 A/A：训练 0.697700 px、留出初始/优化 9.002326/8.883881 px、LiDAR 536,560、visual 257、PCD 各 2,060,152 点、同源 mean/RMSE 10.1207/12.8355 mm，均与 r23/r25 一致；416 条 holdout 现正确全部标为全局训练跨度内。PCD payload 直接解析通过。
  - 全段补充：`e09_reconstruction/e09_reconstruction/full64_fl2vio_color_r38`（注意双层数据集目录）为显式 `--start 0 --duration 0 --max-scans 0` 的 FL2 VIO 外部轨迹重建，15,791,396 点，RGB 非零 10,884,815、零 4,906,581；无降采样，未做遮挡验证。误带默认 15 s 的 `full64_fl2vio_color_r37` 只有 216,948 点，不作为全段结果。r29/r38 已补入 comparison JSON。
  - 最终 6/6 CTest 通过并已 `cmake --install` 到 E 独立前缀。RTK 仅完成参考格式/覆盖审计，未完成 E 接入或 ATE；本任务仍未关闭，未启动正式 R3。
  - 第四轮收窄：`--tum-lidar-origin` 原仅出现在 usage、未解析；现已接到 optimize/reconstruct 的 TUM 读取并写 run_context，默认仍 IMU。底层 `readTum` 已有 `T_wi=T_wl*T_il^-1` 转换。r55 与 r32 的差异来自临时轨迹截断到旧 r23 末端、导致关键帧覆盖不同，不是已证实的转换错误。
  - `common10_base_r56/common10_fl2vio_r57` 统一 10 s 窗口后，FL2-pre（`initial_tum=base20_r1/run/pre...`；此前文字误称 Super-LIO，现更正）因 5863.5 s 附近缺口跳过请求 KF，只有 4 个视觉 KF/213 训练/280 holdout；FL2 为 5/832/1471。r56 有效 264 条初始/优化 15.193/12.226 px，r57 为 1.534/1.153 px；**KF 数和观测集不同，不能作严格 A/B**。新增 `keyframe_selection` 记录 requested/selected/skipped、逐请求时间和失败原因。
  - 初始点面残差跨时间桶比较：r54 与 r46 多数约 5–7 mm，未见 FL2-pre 激光几何整体崩坏；视觉差异更突出。
  - `frame_time_sweep_r58.json`：r23 可评价的 5 个完整帧中 4 个在更早 10–60 ms 处降低重投影 RMSE，末两帧最佳 0；不是统一全局 offset。`frame_pnp_all_landmarks.json`：同批初始三维点独立 PnP 在多数帧达到 0.4–1.1 px，而外部轨迹投影为数–22 px；PnP 相对轨迹修正约 0.9–7.2 cm、0.9–1.4°（首帧小样本）或约 0.9–3.2 cm、0.2–0.6°（其余多数帧），方向逐帧不同。
  - `pre/image_state` 假设已由 r61 关闭：同次回放 99 个共同图像时刻，`image_state-pre@同刻插值` 的平移差 median/P95=0.0359/0.137 mm、旋转模长 median/P95=0.000449/0.001317°；r61 vs base20 的 pre 自身有 median 3.25 mm、0.035°（局部最大 35.8 mm、0.919°）差异，但冻结 r23 416 点交叉投影 r61 pre/image 为 9.321/9.309 px，并不优于 base20 9.002 px。`factor_trace.dt_image_ms` 实际是被消费 factor.stamp−host_stamp，−100/−300 ms 表示上一帧或积压因子，不是相机时钟偏差。pre.tum 无重复时间戳；图像时间与 TUM 锚点精确重合，排除“留出帧主要靠插值”。
  - 严格同 r23 6 KF：`commonkf_base_r59` 与 `commonkf_fl2vio_r60` 仍分别为 257/416、876/1591 训练/留出，说明样本差异不是均匀选帧造成；r59 训练 1.7274→0.6977 px、holdout 9.0023→8.8839，r60 0.8956→0.7663、1.3758→1.4573。r59 初始/优化 PCD 各 2,060,152，r60 各 2,900,355，均无体素降采样且 payload 校验通过。`--keyframe-times` 已加入，显式时间不再吸附图像；首固定状态改为首个成功选择的 KF。
  - `density12_base_r65/density21_base_r66`：增加 KF 未改善。冻结 r23 初始地标和 337 个所有组均未作为 KF 的共同 holdout，初始 RMSE=8.5871 px；优化轨迹-only（冻结初始地标）r59/r65/r66=10.7221/9.4947/10.2284 px。该指标不等于程序 overall optimized（后者使用优化后地标），只衡量轨迹修正。r65 own holdout 29.53→19.16 px 受新三角化/样本影响，不能与 r59 直接排名。
  - `commonkf_base_nolidar_r68` 纯视觉+弱先验仍无泛化收益（holdout 9.0023→8.9804，416 点），排除“LiDAR 权重单独把位姿拉偏”。`densevisual_base_r70` 尝试 91 个图像状态、固定 r59 的 10 个 holdout，实际 81 个视觉 KF（10 个因 TUM 缺口跳过）、8263 训练/938 评价；30 次迭代未收敛、梯度 50407，holdout 9.0168→8.6206（859 有效，79 次查询失败），位姿-only 恶化为 11.515。不能作为修复或稳定稠密 BA 证据。
  - 标定/模型排查：`Pli=-Ril^T*t_il`，FL2 `Pci=Rcl*Pli+Pcl` 与 E `T_ic=T_il*T_cl^-1` 等价；Bright 配置全局快门且 rolling shutter disabled；内参/畸变来源一致。PnP 修正转到 IMU 本体系后仍方向不一，不支持固定杆臂误差。图像区域/跟踪年龄未见单一边缘或长轨迹主因。
  - 代码兼容修复：`lidar_sigma_m` 历史仅解析、未参与权重，曾被临时复用为无量纲尺度；现恢复为 deprecated 的旧键（默认 0.02，不参与求解），新增 `lidar_sigma_scale`（默认 1.0）并实际使用，避免旧 YAML 的 0.02 被误解释成 0.02×。默认 A/A r75 与 r59/r54 完全一致。
  - 固定位姿诊断发现大量仅依赖位姿的 LiDAR 常数块会进入 Ceres 总成本。现当所有位姿固定时，求解中跳过这些 pose-only LiDAR/先验块，`lidar_residuals` 仍保留关联数，新增 `constant_blocks_excluded` 和实际 `num_residual_blocks`；IMU 块因仍可优化速度/bias 不跳过。新增回归 `FixedPosesIgnoreConstantLidarCostForConvergence`，6/6 CTest 通过。r74 排除 704,607 常数块，纯视觉 cost 347.806→343.725，5 次迭代；但训练初始已 0.8956 px、地标位移中位 0.274 mm，因此 r73/r74 的小幅度变化不是该修复无效，而是初值已接近局部最优。此前“常数成本导致地标几乎不动”的强表述仅适用于构造的大常数测试，不应解释全部真实误差。
  - IMU：`imu_lidar12_pcd_r76` 使用 r23 六时间、视觉关闭的 r52 类配置，5/5 区间成功、5 个 IMU 残差、LiDAR 536,560；PCD initial/optimized 各 2,060,152，payload 校验通过。最终梯度约 585，速度/bias 与重力初始化仍未验证，不宣称 IMU 正确或精度提升。
  - 本轮结论：尚未找到可验证的默认精度修复；最强证据仍是 FL2-pre 外部轨迹在非训练视觉时刻与 E KLT/地标不一致；本轮没有完成独立 Super-LIO 轨迹的同窗口 E 对照，而 FL2 VIO 轨迹在同一投影模型下约 1–2 px。增加 KF、纯视觉、时间平移、image_state 替换、去畸变/外参符号均未给出已证实的通用修复。Task 7 保持 in_progress，不启动正式 R3，不宣称 ATE 或超越 FAST-LIVO2。
- **2026-12-15 第五轮视觉几何归因（r91–r113，未关闭）**:
  - 全帧评价：`allholdout_superlio_r91` 固定 r23 六 KF、同一 Super-LIO r84 初值，将 holdout 扩至 KF 范围内全部 96 个非 KF 图像，共 12,162 条；初始/优化/位姿-only 留出 RMSE 为 5.8930/5.5790/5.7452 px，第四象限“初始位姿＋优化地标”为 6.2893 px。`allholdout_fl2pre_r92` 只有 70 帧形成足够共同地标，覆盖不同；不得直接比较总体。r91/r92 各导出 full PCD 2,900,355/2,060,152 点，二进制载荷和有限 XYZ 校验通过，`rgb_voxel_size=0`、无空间去重。
  - 鲁棒 LOO（`robust_loo_r98.json`）：Super-LIO 437 条训练观测总体 LOO RMSE 4.274 px；kf1–kf5 分别 2.937/3.222/6.718/4.481/2.307 px，kf3 鲁棒全拟合仍有 94.5% >3 px。FL2-VIO 558 条为 1.187 px、离群率 1.1%。目标 KF 不参与建图的局部 6-DoF 拟合（r100）在 Super-LIO kf1–kf5 的内联率约 95/88/99/100/88%，说明多数观测可由单一局部位姿解释，而非随机误匹配；但这是样本内拟合，不是独立位姿真值。r99 全局平面 PnP 出现替代分支，其大修正量不采用。
  - 同轨交叉（`same_tracks_cross_trajectory_r101.json`）：固定 r91 的 689 训练 UV 和 10,735 条共同留出 UV，各自轨迹独立鲁棒重新三角化，Super-LIO 训练/留出为 2.824/6.075 px，FL2-VIO 为 0.887/1.721 px；在 r60 另一套 876/1,490 轨道上复现 3.189/5.787 与 0.914/1.383 px。故“同一批 KLT 误匹配”不足以解释轨迹间差异；FL2-VIO 仍只是视觉一致参考，不是 GT。
  - 固定外参/时间/轨迹密度：r102 标准 IMU-origin `T_ic` 优于把 TUM 当 LiDAR-origin 或反向杆臂的解释；r104 训练和留出同时移时并重三角化，Super-LIO 最佳 −10 ms 仍约 4.998 px，0 ms 为 6.004 px，FL2-VIO 0 ms 最佳 1.683 px。r108 逐 KF 单独时移最佳多为 −10…+10 ms，kf3 最佳 −10 ms 后目标仍 3.176 px，不支持统一或单帧大时移。r106 从 bag 起始静止段重放并记录同次 10 Hz/高频 IMU odom（272/5,548 条）；r107 高频轨迹训练/留出仅 2.298/5.811 px，10 Hz 插值不是主因。
  - 刚体与陀螺参考：r109 SE(3) 对齐后 Super-LIO 与 FL2-VIO 的六 KF 位置差 RMS 1.64 cm、姿态差 RMS 0.363°，但不能据此宣称 ATE。r110 用静止段陀螺零偏积分，Super-LIO 各 2 s 区间相对旋转与原始陀螺差约 0.20–0.40°；该量级可造成数像素投影差，但零偏、LIO 修正和时刻归属尚未分开。r105 本质矩阵受近平面退化和多解影响，r111 轨迹混合缺少统一世界/重力对齐，两者定量结果均不用于归因。
  - 因子消融：r103 四象限已覆盖 r32/r34/r40/r43/r45/r46/r47/r86；r34 正确总体值为 1.55596 px。新增 `allholdout_superlio_visualonly_r113` 与 r91 同 KF、同 96 评价帧、同初值，仅关闭 LiDAR：训练 2.5096→0.5736 px，留出 5.8930→5.5292 px，位姿-only＋初值地标为 6.2374 px；r91 视觉＋LiDAR 优化留出 5.5790 px。LiDAR 权重不是阻止视觉泛化改善的主要原因，纯视觉能拟合训练 KF 但不能恢复跨帧一致几何。
  - 当前收窄结论：现象更符合“输入轨迹/图像时刻的逐视角姿态不一致，或视觉观测/坐标链路的帧相关系统误差”，而不是全局固定外参、统一时钟、10 Hz 插值、随机 KLT 离群或 LiDAR 权重单一原因；尚不能在 Super-LIO 后验、E 前端和图像时间之间指定唯一根因。下一步若继续现有数据，应优先做原始图/去畸变与独立 KLT 对应核验，并取得独立姿态/时间或外部真值；禁止用 holdout 选择最优轨迹/逐 KF 时移后宣称精度提升。
  - 本轮未改 E 求解代码；r113 PCD 各 2,900,355 点并校验通过。完整机器可读证据见 `comparison_20261214.json` 的 `visual_rootcause_r91_r113_20261215`及各 run `evaluation/*r9[6-9]*`、`*r10[0-9]*`、`*r110*`、`*r113*`。Task 7 保持 in_progress；`review.md` 未改，未启动正式 R3，无 ATE/超越 FAST-LIVO2 结论。
- **2026-12-15 视觉坐标链路核验（r114–r117，未关闭）**:
  - bag topic 仅 `/livox/imu`、`/livox/lidar`、`/left_camera/image`，没有独立位姿或真值 topic。本轮只能核验视觉前端一致性，不能给出绝对轨迹精度。
  - r114 用 E 的 KLT 参数（600 点、quality 0.01、min_distance 10、21×21、3 层、FB≤1 px、30 次/0.01）处理相同 120 帧；R 为去畸变图分支，Q 共享 R 的 ID/出生帧但跟踪原始畸变图，再用同一畸变模型转回针孔像素。由于 Python OpenCV 4.11 与 E 的 C++ 轨道 ID/生命周期不同，r114 最初按相同数字 ID 比较 E 的数百像素结果作废，仅保留为失败的对齐记录；r115 改用首帧 UV 匈牙利映射，不假设数字 ID 相同。
  - 共享 R/Q ID 的逐 KF 比较：原始图与去畸变图 KLT 坐标差 median 约 0.04–0.06 px、RMSE 约 0.095–0.152 px。首帧映射在 ≤1 px 内匹配 49/53 个 E 地标；映射后 E 与 R 的 KF 坐标中位差约 0.02 px（存活轨道）。没有发现明显的全局去畸变、内参或像素坐标错位，但不同 OpenCV 版本的轨道覆盖不同，不能把该结论外推到全部 217 个地标。
  - r116 对 75 个可靠映射地标、279 条共同训练和 5,355 条共同留出观测做相同键集合三角化：E 原 UV / R 复现去畸变 / Q 原始图跟踪的留出 RMSE 为 6.1509/6.1516/6.1536 px，kf3/kf4 异常仍在。替换 UV 不改变结果，进一步排除该子集上的全局视觉坐标链路错误；这不是全部点或独立特征真值的证明。
  - r117 输出 r91 全部 217 个地标的 initial/optimized PCD，每相 217 点，仅按 landmark ID 保存最后坐标；无体素降采样、空间合并或去重。证据位于 `bright/e04_geometry_ba/visual_frontend_klt_r114/evaluation/` 和 `comparison_20261214.json` 的 `visual_frontend_raw_rect_r114_r117_20261215`。
  - 当前仍不能在 Super-LIO 后验、图像时刻和其他逐帧状态之间指定唯一根因；需要独立时间/姿态证据。Task 7 保持 in_progress，`review.md` 未改，不启动 R3，不宣称精度提升或 ATE。
  - 追加直接对极检验 r119–r121（不使用 r105 的平面 `recoverPose` 分解）：Super-LIO/FL2-VIO 相邻 KF 的 Sampson RMSE 为 kf1→2 `0.709/0.756`、kf2→3 `4.903/0.477`、kf3→4 `0.731/0.828`、kf4→5 `1.962/1.267 px`，最强异常在 **kf2→kf3 相对几何**，不能简单归为 kf3 单帧坏。kf2 或 kf3 端点单独时移约 −35/−30 ms 可在该样本内降到约 0.49/0.60 px，但其他区间偏好不同，不能作为全局时间标定或修复。
  - kf2→3 的 pair-local R/t 交叉：`R_F,t_S=0.624 px`，而 `R_S,t_S=4.903`、`R_S,t_F=5.365 px`，主要指向该段相对旋转；其他段混合不同轨迹 R/t 可能破坏尺度/方向一致性，不作排名。r121 初始陀螺 R 方向用反导致的数百像素结果已修正并重算，修正后轨迹-陀螺相对旋转差约 0.20–0.40°。FL2-VIO 自身使用视觉，其低对极误差部分属于同样图像观测的构造一致性，不是独立真值；仍需外部姿态/时间证据才能决定修复。
- **独立姿态与时间证据验证方案（2026-12-15，仅方案，尚未执行）**:
  - **证据分级**：A 级为外部独立时钟和 6-DoF 测量（硬件触发/PTP＋动捕、双天线 RTK/组合导航或全站仪＋多标记姿态）；B 级为原始 IMU 陀螺、原始消息接收时间和独立视觉前端等“独立于 LIO 修正/E KLT”的一致性约束，不是真值；C 级为 FL2-VIO、旧 TUM 和 E 自身 PnP，只能作参考。现有 Bright bag 无独立位姿/真值 topic，因此只能完成 B 级，不得据此宣称 ATE 或唯一根因。
  - **P0：现有数据的时间链审计（只读，先做）**：逐帧记录 raw header、bag/sqlite 可用接收时间、E `image_offset_s=+0.1` 后时间、实际解码图像 stamp、轨迹 query 区间和两侧 odom 样本；明确接收时间不等于曝光时间，`+0.1 s` 是配置补偿而非硬件同步证据。分别在 raw header、header+0.1、曝光中点未知三种语义下计算查询时刻，不根据重投影误差选择偏移。输出每帧 `dt_to_nearest_odom`、插值区间、gap 和状态时间（扫描 start/end/IMU current time），重点检查 kf2/kf3 及 kf2→3 区间。
  - **P0：原始陀螺独立旋转约束**：使用 bag 起始静止段估计零偏及协方差，给零偏随机游走、角度积分和时间量化误差做区间估计；比较相同物理区间的 `R_gyro(t_a)^T R_gyro(t_b)` 与 Super-LIO/FL2-VIO 的相对 R，重点为 kf2→3。优先用高频角速度与轨迹差分角速度做局部相关，避免把 2 s 积分漂移当成绝对姿态误差；同时比较 10 Hz `/lio/odom` 与高频 `/lio/imu/odom`，区分“IMU 传播已偏”和“激光修正后验/发布状态时间语义异常”。
  - **P0：不依赖 E 数字 ID 的独立图像复核**：保留 r114–r116 的首帧匹配方法，用独立特征（SIFT/AKAZE 或人工选点）复核 kf2→3 的对极几何和相对旋转方向；它只验证“是否 E KLT 特有”，仍不是独立姿态真值。若独立对应也显示同一相对段异常，则进入外部姿态验证；若不显示，优先复查 E 轨道生命周期和具体误匹配。
  - **P1：采集一段可判定的新同步序列（推荐）**：保留 Bright 同类墙面与运动，包含 ≥30 s 静止、慢速 roll/pitch/yaw、平移和一次复刻 kf2→3 的快速转向；同时记录原始图像、camera_info、触发/曝光时刻、IMU、LiDAR、独立姿态和外部时钟。相机优先硬件触发并记录 trigger pulse；若无 PTP，至少用 LED/闪光/动作事件建立公共时间锚。外部姿态采样率 ≥100 Hz 或用陀螺插值，目标是相对姿态不确定度显著小于待判别的约 0.2–0.4°，并记录其时间同步误差。
  - **P1：外部姿态比较口径**：预先标定外部坐标系到 IMU 的固定 SE(3) 与杆臂，使用同一物理时刻插值；只允许 SE(3) 对齐，不允许 Sim(3) 自由尺度。分别报告全局轨迹差、0.1–2 s 相对旋转/平移、kf2→3 单段误差和高频变化，附协方差/不确定度。对 Super-LIO 10 Hz 后验、高频传播和原始陀螺三条时间序列使用完全相同的评价时刻，避免把坐标系或插值差异误判为 LIO 误差。
  - **预先注册的判定矩阵**：①外部姿态在 kf2→3 与轨迹一致，而公共时钟显示固定 `δt`，且按 `δR≈exp([ωδt])` 预测的像素量与实测相符 → 支持时间/状态时刻根因；②统一时间后，外部姿态的 kf2→3 相对 R 仍显著偏离且超过测量不确定度，替换为外部 R 后 direct epipolar 明显下降 → 支持 LIO 相对旋转估计/激光可观测性根因；③外部姿态和时间均一致，但所有相邻 KF 仍有固定方向残差，单一 `δR_ic` 可在独立标定段跨序列验证 → 再检查相机–IMU 外参；④外部姿态、时间和独立图像对应均一致，仅 E UV/地标异常 → 回到视觉数据关联；⑤陀螺传播与外部姿态一致而 10 Hz 激光后验不一致 → 区分激光修正与发布状态，而非归因相机时钟。
  - **防止循环论证**：时间偏移、外参和阈值只能在独立标定序列或预先划出的校准段估计，冻结后在未参与拟合的后续帧/序列验证；不得在 E holdout 上选 `δt`、轨迹源或 PnP 修正后宣称精度。每个结论同时报告共同观测键、覆盖帧数、n、median/RMSE/p95 和不确定度；不同集合不直接排名。外部姿态替换只作离线 oracle 归因，不作为已获得的算法收益。
  - **P2：RTK 数据的边界**：`construction_seq2` 可在完成 base-center ENU、IMU/base 杆臂和时间转换后用于离散位置符合性检查，但现有 GT 仅 16 个检查点，不能验证 Bright 的 kf2→3 姿态或逐帧时间；图像为 CompressedImage，E 尚未接入。未完成这些转换前不得计算或引用 E ATE，也不能把该序列结果外推到 Bright。
  - **交付物与完成标准**：生成 `time_sync_audit.json`、`gyro_relative_rotation_uncertainty.json`、`external_pose_comparison.json`、`decision.json` 和冻结的输入/配置/代码 SHA-256。只有“时钟测量＋外部相对姿态＋独立图像对应”三类证据相互一致，才指定唯一根因并提出最小修复；每次实际 LIVO 调试后仍须输出完整 PCD，`rgb_voxel_size=0`、无体素降采样/空间去重，并校验点数、载荷和有限 XYZ。
  - **P0 执行结果（r123–r126，2026-12-15，仅 B 级）**：证据目录 `bright/e04_geometry_ba/independent_validation_p0_r123/`。①r123 时间审计：120/120 图像均可查询，Super-LIO 10 Hz 最近 odom 样本 |dt| median/p95=3.13/6.62 ms，高频=1.34/2.44 ms，无覆盖缺口；sqlite record−image header median=18.21 ms、p95=34.24 ms，但 record time 不是曝光时间，`+0.1 s` 仍未经硬件验证。②r124 陀螺：六段轨迹−积分陀螺相对旋转差约 0.23–0.46°；kf2→3 的 Super-LIO 10 Hz/高频差为 0.230/0.290°，并非突出最大段，折算等效速率多低于静止噪声尺度。该结果不支持“kf2→3 存在陀螺可独立确认的巨大旋转错误”，但不能排除亚度级、运动零偏漂移或时间语义问题。③r125 独立 SIFT（双向 ratio≤0.75、一对一、E RANSAC 固定内点）：kf1→2 putative/E-inlier=100/85，Super-LIO/FL2-VIO fixed-inlier Sampson RMSE=4.025/3.924 px；kf2→3=250/232，5.733/0.852 px；kf3→4=170/150，1.089/0.669 px；kf4→5=193/172，2.422/1.961 px。kf2→3 异常不是 E 数字 ID/KLT 特有，但重复墙面纹理和共享几何内点选择仍可能是共同偏差。
  - **P0 决策**：`decision.json` 判定轨迹覆盖/10 Hz 插值、E 数字 ID/全局去畸变均不再是首要解释；全局图像时移仍不能由现有证据确定；kf2→3 的显著视觉对极差异与陀螺“非独特大误差”并存，尚不能在 LIO 激光修正、相对 R/t、相机–IMU 外参、时间/状态语义之间指定唯一根因。需要 P1 外部 6-DoF＋硬件/公共时钟；FL2-VIO、SIFT E 和旧 TUM 均不是 6-DoF 真值。
  - r127 已将 P0 全部 JSON 汇总到 comparison 的 `independent_p0_time_gyro_sift_r123_r126_20261215`。P0 目录另存 r91 全部 217 地标 initial/optimized PCD，各 217 点、2604 字节 XYZ payload，有限坐标校验通过，无体素降采样/空间去重。未改 E 生产代码，无残留回放/节点进程；Task 7 保持 in_progress，review.md 未改，不启动 R3，无 ATE/超越 FAST-LIVO2 结论。
  - **用户提供的参考轨迹等级（2026-12-15，优先于此前的谨慎默认）**：用户已核验 FL2 在 **Retail_Street** 的轨迹且确认没有问题，可将指定的 Retail FL2 输出作为本项目的 **user-verified reference / 工作真值**进行相对轨迹和 ATE 比较；报告必须注明来源是用户核验的 FL2，而非动捕/RTK 等外部测量。Bright 的 FL2“大致可用但还差一点点”，只能作近似参考，不能用来仲裁当前约 0.2–0.4° 的细微相对姿态差异或宣称唯一根因。用户最终指定参考为 `/home/ywj/slam_data/pcd/retail_street_livo_official/retail_street_livo_poses_v2.txt`；r128 核验 1351 行、135.000 s、约 100 ms 间隔、四元数有效，与 `retail_full_fl2_vio_r5/pre` 的位置/姿态中位差为 1.75 cm/0.073°，与 post/vio 位置差约 5.5–5.6 cm，故按 **IMU-origin** 使用。SHA-256 与 provenance 已写入 `e_20261214/retail/reference/retail_reference_provenance_r128.json`。
  - **Retail 首次对照 r130/r133（2026-12-15，单次运行，非最终精度结论）**：r129 确认实际图像 640×512 rgb8、起始约 5 s 静止；`camera_pinhole.yaml` 的 1280×1024+scale 0.5 已换算为 fx=646.78472/fy=646.65775/cx=313.456795/cy=261.399612，禁止直接用 Bright K。r130 沿用通用 0.25 m 参数，SE(3) 后位置 RMSE=1.078 m、总姿态 RMSE=1.401°；r133 改为接近官方 Retail FL2 的 blind=0.8、体素/地图 0.5、KF 迭代 5、max_points=50（其他 Super-LIO 参数不变），位置 RMSE=0.05234 m、yaw RMSE=0.683°/median=0.187°，总姿态 RMSE=2.708° 主要来自 roll/pitch。由于 SE(3) 只用位置拟合且平面轨迹对 roll/pitch/重力对齐约束弱，**总姿态 RMSE 不作为绝对姿态结论**；以 yaw 和相对 RPE 为主。两次均在 `946685480.999–946685484.049` 出现同一约 3.05 s odom gap，评价跳过 >0.25 s 缺口，不能宣称全段稳定。结果见 `retail/evaluation/retail_reference_ate_r131.json`、`attitude_breakdown_r134.json`、`retail_reference_comparison_r128_r135.json`。
  - r135 使用 r133 轨迹和缩放后的 Retail K 重建全段几何，初次未加 `--max-scans 0` 仅 30 扫描/36 万输入，已明确标为小窗口；正式全扫描 run 为 `retail/retail/e09_reconstruction/superlio_r133_full_allscans`：输入 4,800,000 点，输出 initial/optimized 各 **3,945,921** 点，轨迹前/缺口 missing pose 159,793、range 694,286，未放大 gap 阈值；PCD 校验通过，`rgb_voxel_size=0`、无体素降采样/空间去重，initial=optimized（同一输入轨迹，无 BA 修正）。本轮未改 E/Super-LIO 生产代码，无残留回放进程；Task 7 仍 in_progress，review.md 未改，不启动 R3，不将 Retail 单次结果外推为 Bright 根因或超越 FAST-LIVO2。
  - **彩色 PCD 现状 r136–r140（2026-12-15，回答“还不能输出照片级点云吗”）**：可以输出真实图像着色的全量点云，但当前不是照片级。Bright 既有 `full64_fl2vio_color_r38` 为 15,791,396 几何点、10,884,815 着色（68.93%）；Retail 新增 `color_r133_superlio`：3,945,921 点、2,583,849 非黑 RGB（65.48%），`color_r137_fl2ref`：4,025,202 点、2,630,834 着色（65.36%）。两者均 `±1 s` 候选图像、mean_views≈11.2，全部 XYZ finite，PCD payload/点数/RGB 计数校验通过，`rgb_voxel_size=0`、无体素降采样/空间去重。E 明确 `occlusion_verified=false`：无深度缓冲或几何可见性检查，强图像边缘拒绝不是遮挡检验；约 34.5% 未着色点保留黑色/默认 RGB，不能通过删点提升覆盖率。
  - 同视角预览 `retail/retail/e09_reconstruction/view_previews/comparison_t946685452.900_off15.jpg` 显示文字/海报可辨认，但有明显孔洞、稀疏、偏灰和边缘串色/重影；即使用户核验的 FL2 参考轨迹也未消除，说明照片级差距不只来自轨迹，还涉及曝光/视角选择、遮挡、密度/表面重建和可能的时间/外参细部。预览脚本曾误用紧凑 PCD 布局、多次把行向量旋转方向改错，均已明确为临时脚本问题；E 源码 `calibration.cpp:115-118` 和 FL2 用法确认 `Rcl/Pcl: p_c=Rcl p_l+Pcl`、`T_ic=T_il T_cl^{-1}`，未发现 E 外参方向反了，未改生产代码。其他 45/80/110 s 预览曾出现近空画面，尚不能据此判定地图缺失或轨迹错误，不用于效果结论。
  - 下一步若以照片级成品为目标，应单独立项：保留全部源点，增加深度缓冲/多视角几何一致性遮挡检查、曝光与白平衡选择、边缘串色抑制、重复点颜色冲突统计，以及可选 surfel/mesh/纹理重建（属于表面成品而非原始 PCD 降采样）；先用 Retail 已核验参考轨迹做算法对照，再回到 Super-LIO/Bright。不得把彩色覆盖率或预览外观当成 ATE/精度提升。
  - **完整 Retail＋仅着色点交付 r143–r145（2026-12-15）**：用户要求“不要把黑点放进来，并把完整 retail 跑完”。发现 r136/r137 虽有 `--max-scans 0`，但未取消默认 `--duration 20`，实际仅前 20 s/200 图像/480 万输入点；不得称全段。r143 显式 `--start 0 --duration 0 --max-scans 0 --color`，使用用户核验的 `retail_street_livo_poses_v2.txt`，处理 **1,355 scans、1,355 images、32,520,000 input points**，输出 29,408,784 几何点；range 过滤 3,030,704、轨迹起点前 missing pose 80,512、gap=0、after_end=0。成功着色 22,016,585，未着色 RGB(0,0,0) 7,392,199，耗时约 28 min。
  - 交付文件 `retail/retail/e09_reconstruction/color_full_fl2ref_r143/maps/colored_only_xyzrgb.pcd`：FIELDS `x y z rgb`、SIZE `4 4 4 4`、TYPE `F F F U`、16 B/点，**22,016,585 点、zero_rgb=0、finite XYZ 全部通过**，payload=352,265,360 B、文件 352,265,568 B，SHA-256 `4dd3c39cd09f86b3ff7d5f58709906788df14df2dd9662e212e5e403035e5f98`。仅以 packed RGB bits !=0 过滤未着色默认黑点，XYZ/RGB 共用同一布尔 mask；非零深色真实颜色与跨帧重复源点保留，`rgb_voxel_size=0`、无体素降采样/空间合并/空间去重/离群点删除。原始 36 B field 全量彩色云和 initial/optimized geometry 保留供审计。校验见 `evaluation/colored_only_delivery_validation_r145.json`，全段俯视 `maps/colored_only_top_preview.png`。遮挡仍未验证，不宣称照片级或精度提升；未改生产代码，Task 7 状态不变。
  - **颜色归因与保守共识 r146–r157（2026-12-15，实验性 E 颜色路径）**：r146 备份旧 `multi_view_color.cpp`，r147 改为最多 12 个正常视角、逐通道中位数后的最近真实观测 medoid，并允许高光/强边缘视角回退；前 20 s/4,025,202 点中着色 2,941,947、回退 311,113，几何与 r137 一致。新增 Retail 全段原图统计 `retail/evaluation/retail_image_exposure_r155.json`：1,355 张原始 rgb8 图的灰度 ≤5 比例几乎为 0，三通道均 ≥250 的像素平均约 3.55%，故 PCD 黑点主要是未着色默认值而非拍到黑色物体；该统计不是逐点遮挡真值。
  - 预览修正：临时脚本此前把 PCD RGB 再做一次 BGR→RGB，且 trajectory 名称映射缺少颜色 run 键；已修正为 PCD RGB 直接显示、按颜色 run 名取同一 FL2 参考轨迹。`comparison_t946685447.900_off10.jpg`、`...452.900_off15.jpg`、`...456.900_off19.jpg` 及 `color_modes_r156_off*.jpg` 可用于同轨迹、同点集定性对照，不再沿用偏蓝/偏灰旧图作为颜色算法证据。
  - r149–r151 因脚本漏 source 工作区 `install/setup.bash`，Livox 类型支持加载失败，虽进程 rc=0 但 scans/points=0，**明确为无效空读取，不得作为实验结果**；代码随后增加“请求重建但 LiDAR 解码为 0 即失败”的入口保护。r152–r154 补齐环境并恢复 4,025,202 点，initial PCD 与 r153 SHA-256 `281a67fadd3e0b95dbff6b791031f46d0e4f2a9231fbaa8fc556285cce1667f7` 一致。
  - r152=`medoid_conflict`、r153=`best`、r154=`nearest`：三者着色均为 2,941,947、候选视角 51,582,618、mean_views=12.8149，最终未着色 1,083,255；其中 r152 仅在 ≥3 正常视角且 best 到通道中位数 RGB 距离 >45 时替换，触发 150,782 点、实际改变 150,165 点，占 2,555,296 个可共识点约 5.9%，而非像 r147 对全部点强制 medoid。r153/r154 不计算冲突替换。r152 的最终未着色分类为视野外且无深度/入射角拒绝 1,078,705、仅深度拒绝 4,550、无位姿/图像/无效投影/入射角最终项均为 0；候选级过曝拒绝 6,497,124、边缘 92,737。旧 `edge_only/exposure_only` 零字段已移除，避免把“回退后仍未着色”误归因于曝光。
  - r157 保持相同 20 s 扫描与几何，仅将图像候选窗 ±1 s→±3 s，并增加图像专属前后读取上下文各 3 s；实际加载 229 张图、候选 149,335,395、mean_views=37.10，着色 3,168,318（+226,371），未着色降至 856,884；initial PCD SHA-256 与 r153 完全相同，证明扫描/几何未变。预览见 `color_modes_r156_off10/15/19.jpg`：覆盖增加，但新增远时视角也伴随彩色散点/串色风险，不能只看着色率宣称更清晰。图像上下文参数为 `color_image_pre_context_s/post_context_s`，默认 0；选择策略为 `color_selection=best/nearest/medoid/medoid_conflict`，`color_max_views` 与 `color_incidence_min_cos` 现已实际读取/生效。
  - 新增 `tests/test_multi_view_color.cpp` 覆盖冲突门限、best/nearest、无图像计数和局部遮挡；当前 **7 个 CTest 可执行文件全部通过**，其中新增 `test_multi_view_color` 含 4 个 gtest 用例。新增实验性局部 LiDAR 深度缓冲：仅使用相机时刻 ±`color_occlusion_local_window_s` 的源点、3×3 最小深度，当前点 z 超过前景 `color_occlusion_margin_m` 才拒绝；无局部深度支持则保留，被拒视角也不进入高光/边缘回退。它不是全局遮挡验证，`occlusion_verified` 仍为 false。r158 全段历史深度诊断（`evaluation/occlusion_probe_r158.json`）显示 0.25 m 冲突比例随视角约 1.4%–12.9%，受移动/重复表面和点云厚度影响，不能直接作为硬过滤真值；r159 的 0.5 m 局部门限结果需另行核验，未提前宣称有效。
  - r159 实际拒绝 389,517 个候选视角（约总候选 0.76%），着色 2,937,088（较 r152 少 4,859），最终未着色 1,088,114；同视角 `color_modes_r160_off10/15/19.jpg` 未显示足以证明玻璃/招牌串色被稳定消除的收益，因此**不进入 r164 全段默认路径**，`color_occlusion_check=false`。该实验保留为可选诊断，`occlusion_verified` 仍为 false。
  - **仅未着色点宽窗补色 r161–r163**：r161 先用 Python 对同序、同几何的 r152/r157 记录做离线合并，只允许 r152 的 zero-RGB 记录采用 r157 颜色；2,941,947 条已有 RGB 全部逐字节保留、非 RGB 字节不变，新增 226,371 点，最终 3,168,318 着色/856,884 未着色。预览 `color_modes_r161_off10/15/19.jpg` 显示原有近时招牌/海报颜色不被宽窗重选，空洞覆盖增加。
  - C++ 随后实现 `color_fill_candidate_time_window_s` 第二遍，只处理 `has_color=false` 子集，并用完整源点作为局部深度支撑。r162 首次复现出现主遍也读取额外 29 张上下文图的问题（primary=2,947,890，PCD SHA 不同）；新增 `CameraFrame::in_requested_time_window` 与 `ColorPassOptions::requested_time_window_only`，主遍排除额外上下文、补色遍可使用全部图像。r163 恢复 primary=2,941,947、fill input=1,083,255、newly colored=226,371、final uncolored=856,884，`colored_map.pcd` 与 r161 **逐字节一致**，SHA-256=`389fe7d6b0e8634650cedabd3b9ce7d5b603fcb53c3942adb61ea41cc4fcef2e`。r162 仅作为已定位并修复的中间对照，不用于最终效果结论。
  - 最终测试为 7 个 CTest 可执行文件全部通过，其中 `test_multi_view_color` 含 4 个 gtest 用例，已 `cmake --install` 到 E 独立前缀。r164 使用与 r163 相同的主窗 1 s、补色窗 3 s、冲突门限 45、关闭遮挡，显式 `--start 0 --duration 0 --max-scans 0 --color` 跑完整 Retail；结果和仅着色交付校验需在完成后记录，不能提前引用 r143 的旧点数/SHA。
  - **完整 Retail r164–r165（2026-12-15）**：`color_full_fillonly_r164` 于 10:07:13–10:38:31 完成，约 31 min 18 s，rc=0；处理 1,355 scans、1,355 images、32,520,000 input points，输出 29,408,784 点，range=3,030,704、before_start/missing_pose=80,512、gap=0。initial PCD SHA-256=`361d3b6a83cfff831e2d89a2e98f58f5aeccd10304b24d01694b130e9c9d6ac7`，与 r143 完全一致，证明几何未被颜色策略改变。
  - r164 主遍着色 **22,501,566**，宽窗只对剩余未着色点新增 **1,787,841**，最终 **24,289,407**（82.592%），未着色 **5,119,377**；相比 r143 的 22,016,585 多 **2,272,822** 个着色点。主遍 mean_views=12.5379，补色遍对 6,907,218 个主遍未着色点的 mean_views=2.4958。冲突门限在合并计数中触发 2,452,853、实际改变 2,438,233；最终未着色为视野外 5,111,193、仅深度 8,184，其他最终类别为 0。该计数仍不表示遮挡已验证。
  - 交付 `color_full_fillonly_r164/maps/colored_only_xyzrgb.pcd`：**24,289,407 点**、`FIELDS x y z rgb`、`SIZE 4 4 4 4`、`TYPE F F F U`、16 B/点；payload=388,630,512 B、文件=388,630,720 B，SHA-256=`2f2c43fdd375b41644ad9601e7120e86c0f37abac1e6d63a3559d8bc043e67ef`。r165 校验 `PASS`：zero_rgb=0、finite XYZ 全部通过，并分块逐记录核对交付 XYZ/RGB 与源 PCD 的非零 RGB mask 完全对应。仅排除 packed RGB(0,0,0)，非零深色和跨帧重复源点保留；无体素降采样/合并、空间去重、离群点删除或补洞。原始 36 B field 全量云与 initial/optimized geometry 保留审计，俯视 `maps/colored_only_top_preview.png` 仅绘制时抽样。
  - 全段中后段定性对照：`view_previews/color_modes_r166_full_off45.jpg`、`...off80.jpg` 为 r143 与 r164 在相同 FL2 参考位姿下的投影，r164 覆盖更密、BURGER KING 等招牌更完整；仅为目视记录，未计算独立清晰度评分，不作为 ATE 或颜色精度证据。
  - 证据：`evaluation/color_metrics.json`、`pcd_validation.json`、`run_context.json`、`colored_only_delivery_validation_r165.json`、`evaluation/retail_image_exposure_r155.json`（位于 `retail/evaluation/`）。本轮只改 E 实验性颜色/读取与测试，未改 A/B/C/D 生产算法或 `super_lio`，未提交 git，未启动正式 R3，`review.md` 未改，Task 7/12 不因此关闭；不宣称照片级、遮挡正确、ATE 改善或超越 FAST-LIVO2。
  - **用户反馈“稳定性不错但仍有散布”后的收紧诊断 r167–r174（2026-12-15，交付层实验）**：r167/r168 对完整 29,408,784 几何点建立 KDTree，最近邻距离中位约 5.25 mm、P99≈29.9 mm，>0.10 m 仅 0.0447%（随机样本）；10 cm 内 count≤4 为 53,032 个全量点（0.180%），5 cm 内 count≤4 为 251,748（0.856%）。r170 距离审计显示 >20 m 稀疏结构会被统一半径阈值大面积误删（80–120 m 档 A/B 分别约 85.1%/99.9%），故加入近似 LiDAR range>20 m 不删的保护。此前“435 帧附近轨迹缺口”说法不适用于本 FL2 参考；该参考在 481–484 s 连续，缺口属于 Super-LIO r133 对照。
  - r171 进一步要求低支持候选的邻域 scan_id 只有 1 个；有跨帧支持的候选保留，不做体素合并、空间去重、坐标平滑或 RGB 修改。safe=`r=0.10m,count≤4` 删除着色 7,472，保留 **24,281,935**；balanced=`r=0.05m,count≤4` 删除着色 42,095，保留 **24,247,312**；strong=`r=0.05m,count≤6` 仅再删 1,417，未单独导出。原始 r164 全量 36 B field 云与原始仅着色云均未覆盖；收紧 PCD 是明确的 derivative outlier-removal 交付，不再声称保留全部源离群记录，但保留所有通过过滤的重复源点。
  - r172 随机 120,000 个着色点、10 cm 邻域/至少 12 点的 PCA：法向 RMS 中位 5.15 mm、P95 11.47 mm；abs plane residual P90 中位 8.15 mm、P95 18.21 mm。包含真实曲率、边缘和植被，不是重影真值；结果不支持“存在大量 5–10 cm 整体厚层”的推断。r174 同视角预览 `tight_delivery_r174_off45/80.jpg` 显示 balanced 与原始差异轻微，故不得宣称明显消除重影。若需进一步显著收紧，应另做墙面/招牌表面约束或 surfel/mesh，而不是继续提高离群删除比例。
  - r173 校验 PASS：两版均为 `x y z rgb` / 16 B、finite XYZ、zero_rgb=0，并通过按源顺序的精确 16 B 记录子序列匹配，确认坐标/RGB/顺序未改。safe SHA-256=`e282ef98117572359da53dfd616146879063afa81c48301b35fcaed2dcc8414f`；balanced SHA-256=`4eb574bac7a40b804f3d05d8f1a24066ee4e4fbd4a20ae1ac7f41349bdc8aca8`。证据：`evaluation/outlier_support_diagnostic_r167.json`、`support_all_r168.json`、`outlier_range_audit_r170.json`、`tightened_crossscan_r171.json`、`local_plane_thickness_r172.json`、`tightened_delivery_validation_r173.json`。本轮未改 E 生产代码、未跑新的 LIVO 优化，无 ATE/精度提升结论。
  - **用户纠正目标（2026-12-15）**：用户明确“不是清理，散乱点都是真实数据，应该归到该去的地方”。停止把离群删除/平面吸附作为修复方向；r171 safe/balanced 仅保留为过滤实验，不称为归位或最终成果。随后只做位置/时间/轨迹归因，所有实验保留源点数、ID、时间和 RGB，除非另有明确记录。
  - **时间与外参复核 r175**：Livox `offset_time` 为 ns、相对帧首，E 使用 `header+offset`；`T_il` 与 FL2 `p_imu=R_il p_l+t_il` 一致。TUM 节点与扫描首/中/尾统计无统一整帧偏移（最近节点相对帧首中位约 0.00017 s），不支持全局 ±0.1 s 平移。原始陀螺与 TUM 的帧首→帧尾旋转差中位 0.0861°、P95 0.1909°，扫描自身旋转中位 1.35°；这不是误差真值，只说明 10 Hz 后验插值与高频传播可能存在帧内形状差。
  - **陀螺塑形消融 r176/r180/r192（未接受）**：在 80 s 附近 443,799 点上，按陀螺累计旋转重塑 TUM 区间并分配/不分配端点残差。r176/r180 初版误用线性位置+se3 近似旋转作为 old pose，负面结果只能代表该错误近似；r192 改为 E 精确 `expSE3(logSE3(ΔT)α)` 后，端点拟合版位移 mean 16.26 mm、P95 44.22 mm，但固定旧邻域三维跨帧 RMS 中位比 1.275、>5% 恶化邻域 80.4%，法向 std 中位比 0.931。零残差版更差。**不生成全段云、不宣称归位有效**。
  - **逐帧参考地图 ICP r185–r190（未接受）**：21 帧对官方 FL2 地图 point-to-plane ICP 的 fitness 0.925–1.0、RMSE 0.002–0.018 m，但平移修正不连续，scan803/804 z≈−11.0/−9.0 cm 后又回落；固定邻域三维 RMS 中位比 1.288、恶化 81.4%，法向 std 改善约 7%。到官方地图 NN 中位由 5.45→4.81 mm，但该指标混合密度/覆盖且可能过拟合参考。不能作为可靠逐帧轨迹修正，未推广全段。
  - **官方地图与轨迹同源性 r183/r199–r201**：官方 `retail_street_livo_rgb_v2.pcd` 与 E r164 在相同 80 s 位姿渲染中，官方招牌明显更聚拢。官方彩色保存只把能投影到当前 VIO 图像内的点加入 `laserCloudWorldRGB`（`LIVMapper.cpp:2330-2348`），而 E 保留任意历史视角着色点，覆盖/筛选不同，不能把全部视觉差当几何误差。v1 vs v2 TUM 的位置差中位 4.48 cm/P95 14.47 cm、旋转中位 0.261°；用 v1 重建 80–88 s 后对官方 NN 中位 12.7 mm，而 v2 约 5.7 mm、>5 cm 比例 21.0% vs 7.5%，故不能改用 v1。r200 的 ROI 坐标框混入街道另一侧/远表面，平面拟合无效，其层厚百分比不得引用。
  - **FL2 body 短回放 r193–r195（限定结论）**：独立 ROS_DOMAIN_ID=217 从 bag 70 s 回放，录制 153 帧 `/cloud_registered_body` 与 `/aft_mapped_lidar_to_init`，同戳精确匹配 153/153、3,677,968 点。冷启动世界原点与袋首参考相差约 25 m，未做 SE3 对齐前禁止比较绝对 NN。局部帧间三维 RMS 中位：FL2 LIO-only body≈11.14 mm，E 同时间窗≈10.67 mm；模式/覆盖不同，不支持“官方 IMU 去畸变链显著更紧”的结论，也不是完整 LIVO 对照。
  - **E 自身 LiDAR BA r196–r198（未接受）**：80–88 s、9 KF、231,782 LiDAR 观测，无视觉/IMU，cost 2150.69→2019.46；关键帧修正 ≤0.86 cm、≤0.08°，比 ICP 连续。但用 optimized_dense 重建同一 1,783,235 点后，固定邻域三维 RMS 中位比 1.0355、法向 std 比 1.0159，均略恶化；训练 cost 下降不等于地图归位，未跑全段 BA。
  - **逐点轨迹查询时间扫描 r203（否定全局时移）**：在 80–88 s 原始重建中随机 150,000 点，先从精确 TUM 位姿恢复相对坐标，再以 `t+δ` 查询并重建；δ∈[−0.12,+0.12] s。δ=0 时官方 NN 中位 5.62 mm、P90 28.99 mm、>5 cm 7.51%；±10 ms 分别升至 7.26/7.14 mm，±20 ms 升至约 9.8/9.6 mm，±120 ms 约 46 mm。最佳值为 0，不支持用统一 LiDAR/轨迹时间偏移修复。该 NN 仍混合覆盖与密度，不是 ATE。
  - **当前停止点与下一步**：尚无经过验证的全段坐标修复，不交付 r176/r180/r192/r185/r196 实验坐标云，不覆盖 r164。已确认不能靠删点、强制平面投影、简单 v1 轨迹或逐帧 ICP 解决。FL2 有 `/LIVO2/imu_propagate` 高频传播状态和 `/LIVO2/imu_propagate_meta`（posterior seq/latest_ekf_time/IMU stamp），E 下一步应获取与 TUM 后验序号绑定的高频状态或直接接入同一 IMU 传播链，核查 `last_lio_update_time/prop_end_time`、VIO 图像时刻与逐点 stamp 的对应；再以相同原始点做小窗口 A/B，并同时报告官方 NN、法向/切向、跨帧连续性和非目标区域。没有这些状态前，不得把猜测的位姿修正称为“归位”。
  - **广泛文献与公开仓库调研 r204（2026-12-15，仅研究/源码核查，未编译运行算法）**：针对“真实观测归位而非删除/体素合并”，优先候选为：① Global-LVBA（arXiv:2409.10868；官方仓库 2026-01 首次公开、2026-05 更新）直接接收逐帧 body PCD、图像、LiDAR/相机 TUM，先跑 LiDAR BA，再做 LiDAR 平面辅助的视觉 BA。源码确认视觉 BA 的参数是相机位姿与视觉 3D 点，不反向优化 LiDAR 扫描位姿；彩色导出有体素降采样且未发现完整优化 TUM 写回，因此只能提取 LiDAR 状态并以原始 `(scan_id,point_id,t,p_l)` 重放，不能直接采用其彩色 PCD。② RESPLE2（arXiv:2610.37602）有 ROS2 Humble 代码和非均匀 B 样条/LVIO/全局精化，源码在每个点的 `time_ns` 查询样条；未发现完整 TUM/控制点落盘，需补导出并核查外参/时间基准，不能假设可直接导入现有 TUM。③ SE(3)-LIO（ICRA 2026）及 SE(3)-LIVOM 有 ROS2 Humble/Livox 与 Python `register_frame(points,point_times,imu,stamp)` 接口，重点为 SE(3) 传播和相对位姿不确定性的运动补偿；仍非逐点后验轨迹导出。④ 2Fast-2Lamaa 用连续 IMU 预积分建立逐点时刻轨迹，可发 dense undistorted body cloud 和 `/imu_rate_odom`；当前主分支面向 ROS2 Jazzy/Ubuntu24.04，Avia CustomMsg/环境需适配。⑤ RKO-LIO（RA-L 2026，MIT）提供 pip 与 ROS1/ROS2 bag 读取，可作为最低成本的新前端对照，但不含全局 BA。⑥ HBA/Voxel-SLAM 适合全局/回环一致性，不直接解决帧内逐点后验；HBA 输入逐扫描 PCD+pose.json，内部降采样且不保留源 ID。SLICT2/Coco-LIC 作为连续时间 LIVO 备选。
  - **明确降级的“新方法”**：AC-LIO 的逐帧残余运动反向补偿高度相关，但官方 `Cyberkona/AC-LIO` 核查时只有 README、承诺后续释码；LIO-MARS 也仍在整理完整代码，均不能当作现成依赖。FAST-LIVO-RS 针对相机卷帘行时刻而非 LiDAR 点时刻，代码申请制、数据未公开；本机资料记录 MV-CB013-A0UC-S 为全局快门（仍应以相机 XML 最终确认），故不是当前首要方向。未核实到可靠的 FAST-LIVO3/Point-LIO2 官方实现。Gaussian-LIC2、GS-SDF 等可用于表面/渲染诊断或成品，但其高斯/mesh 不保留原始扫描点 ID，PSNR/渲染清晰度不能证明原始点坐标归位。
  - **建议的小窗口顺序**：先补 FL2 `/LIVO2/imu_propagate` 与 posterior seq 绑定（既有 P0，未被外部检索替代）；同时以同一原始 bag 做 RKO-LIO/SE(3)-LIO 独立前端对照，再评估 Global-LVBA 的 LiDAR BA 与 RESPLE2 连续时间后验。所有方法只输出修正轨迹/逐点变换，最终仍重放同一批原始点；固定 80–88 s 并增加非目标区域，报告跨扫描法向/切向连续性、轨迹局部连续性、留出图像光度/边缘和官方地图 NN（仅辅助）。若 cost/ATE/渲染改善而跨帧几何恶化，立即停止，不扩全段。磁盘当时仅约 6.5 GB 可用，全量导出前必须核查空间；本轮未生成新实验坐标云，未覆盖 r164。
  - **Global-LVBA/BALM2 受控试验 r205（未接受，停止扩窗）**：复用官方 `include/BALM`，独立 C++ runner 读取逐扫描 body 点与 TUM，不构建 ROS1/SiftGPU/视觉模块。输入为 r197 同一 80–88 s 源保留 PCD 的前 20 扫描（80.0–81.9 s）、440,085 点；用原始 v2 TUM 在扫描首时刻恢复 IMU/body 坐标，world roundtrip 最大误差 1.8e-14 m。`point_id%5==0` 共 87,983 点不参与优化，训练 352,102 点；未做任何体素输出或空间去重。Stage2 参数 root=0.5 m/eigen=0.08，1,549 个有效体素，mean λ0 0.000393499→0.000347305；另做首帧 gauge fix 变体与 Stage1 root=1.0/eigen=0.2（1,268 体素，λ0 0.00146427→0.00136254）。修正幅度 fixed Stage2 平移中位 4.24 cm/max14.41 cm、旋转中位0.174°/max0.366°，对 0.1 s 相邻扫描并非毫米级小修正。零修正重放逐点恒等、邻域比值≈1，排除索引/变换实现错位。
    - fixed Stage2 整扫描重放：固定旧邻域跨扫描 3D RMS 中位比 1.0674，56.8% 邻域恶化>5%，法向 std 比0.9521；但 54,144 个保留点对“其他扫描旧 train 点”的点面绝对残差均值 12.770→13.848 mm，仅43.6%改善。逐点时刻插值修正：3D比1.0429，保留点均值12.770→14.208 mm。Stage1 整扫描/逐点也未通过（保留点均值13.358/13.652 mm，3D比1.0857/1.0534）。
    - 同点官方地图 NN：零修正基线中位5.344 mm、P90 22.264 mm、>5 cm 5.456%；fixed Stage2 scan 为6.189/24.924/5.584%，time 为6.260/25.843/5.670%；Stage1 time 为6.017/24.678/5.609%。官方 NN 同样不支持接受。
    - 证据：`e09_reconstruction/balm80_r205/` 下 `input_preparation.json`、`solver/`、`probe20_*/evaluation_*.json`、实验 PCD 与 `official_nn_r205.json`；临时 runner/准备/重放脚本在 Windows Temp `e_r205_balm`（prepare_balm.py、balm_runner.cpp、replay_eval_balm.py）。这些 PCD 仅审计，不是归位成品，不覆盖 r164。结论仅限当前 20 帧、扫描锚点 BALM2；不能外推为 Global-LVBA 视觉 BA、HBA 全局 PGO 或 RESPLE2 连续时间后验无效。
  - **RKO-LIO 0.4.3 独立前端对照 r206（未接受替换）**：临时 Python3.11 venv + CustomMsg 适配，处理 183 帧（70–80 s 预热，80–88 s 评价），80 个评价扫描、1,783,187 个共同有效点，无丢帧。RKO 按 IMU/base 0.5–60 m 过滤，E 为 0.3–120 m，因此严格 A/B 按 `(scan_id,source_point_index)` 对齐，不假设整帧等长；公开 `register_scan` 不返回逐点 SE(3)，未伪造。严格留出查询扫描的平面指标（24,058 patches、7,036 planar）：raw+单一末端位姿 19.8227 mm，RKO 去畸变到末端 14.8630 mm，FL2/v2 逐点时刻补偿 13.1320 mm；30,000 点官方地图 NN 中位分别为 15.970、7.241、5.549 mm。只用 70–80 s 拟合刚性 SE(3)、冻结后评价 80–88 s，位置 RMSE 0.2623 m/max0.4486 m、姿态 RMSE4.7507°；无 Sim(3)、无逐帧 ICP。结论：RKO 明显优于完全不去畸变，但仍不如当前 FL2/v2 逐点补偿，自身轨迹也不支持直接替换。`same_source_80scans/b_rko_end.pcd` 是“RKO 帧内形状+同一 FL2 末端位姿”的混合云，不是 RKO 自身世界轨迹成品。证据：`new_frontend_r206/final_summary.json`、`strict_heldout_plane_metrics.json`、`point_correspondence.npz`、`trajectory_se3_holdout.json` 与 `repro_scripts/`。
  - **FL2 高频传播采集与重放 r207（未接受；运行时限制必须保留）**：成功 meta 采集使用 `/home/ywj/slam_data/output/a_current_20261211/ws/install/fast_livo_split/lib/fast_livo_split/fl2_lio_node`（SHA256 `b69acb066c2b467b2c41752e81a6aac8580de27af08bde86185af03c280c51f2`）overlay，不是严格 December6 D 安装，也未显式固定 RMW；严格 r193 D/Cyclone 另采到传播但 ELF 无 meta，后续补 meta 失败。因此传播形状只能作为机制诊断，不能声称复现 r164 的同一二进制后验。已确认 `latest_ekf_time` 对应 LIO header，源图像 header+0.1 s=`/lio/fl2/image_time`=body/EKF 时刻，v2 与这些节点对应；v2 是实际图像调度/EKF 更新时刻，不应简单命名为扫描首或扫描末。`/LIVO2/imu_propagate` 从 latest EKF 状态高频传播，不是自动逐点后验轨迹。`prop_vs_se3_shape.json`：136 样本/71 连续区间，局部位置差中位1.599 mm/P95 7.124 mm/max17.512 mm，旋转差中位0.1249°/P95 0.3770°。
    - endpoint-fast 重放仅用与 v2 完全匹配的连续区间，把传播局部形状锚到 v2 并以 SE(3) 端点修正回同一后验；65 区间修改1,448,320/1,783,235 点，修改位移中位13.42 mm/P90 32.57 mm/P99 69.86 mm，未修改点严格不动。changed-only 保留点面均值13.336→13.913 mm，仅48.46%改善；跨扫描3D RMS中位比1.2146，90.83%邻域恶化>5%，法向std比1.0568；官方NN中位5.613→5.850 mm，>5cm 7.528%→7.819%。不采纳，不扩全段。
    - 坐标身份核查：r207 `/aft_mapped_to_init` 与 v2 直接平移差约24–26 m、旋转约36°仅为冷启动世界原点/yaw不同；`/aft_mapped_lidar_to_init` 与 IMU 输出旋转相同、平移差恒为约5.55 cm，符合 `t_il` 杆臂，v2 为 IMU 位姿而非 LiDAR 位姿，E 的 `T_il` 方向一致。
    - `node_constant` 对照按官方“区间点先去畸变到 t1，再统一乘 t1 后验”的语义实现，公式为 `T_v2(t1) T_lio(t1)^-1 T_lio(t)`（所有量先转到同一局部坐标系）。有效版本仅为 `replay_node_constant_v3`：65区间/1,448,320点，位移中位7.78 mm/P90 25.27 mm/P99 68.13 mm；保留点面均值13.4735→13.8688 mm、改善比例39.50%，跨扫描3D中位比1.1354、79.88%恶化>5%，深度std中位比1.0268。不采纳。`replay_node_constant` 与 `_v2` 分别因局部/全局旋转混用和重复转置产生米级异常，已各写 `INVALID_ALGEBRA.json`，不是科学结果，禁止引用。
  - **LiDAR–IMU 外参局部敏感性 r208（未发现可采纳方向）**：在 r197 前30扫描、250,000点固定子集上，从 RKO `raw_xyz` 恢复原始 LiDAR 点，分别对 `T_il` 右乘单轴 ±0.2°/±0.5° 和 ±10/±20 mm，并用完全相同的逐点 v2 位姿投影；固定基线邻域和 train/holdout 平面。基线16,197跨扫描邻域、34,810保留平面，点面均值12.590 mm。所有 ±0.2° 旋转均未使点面均值下降，±0.5°明显恶化；平移也没有同时改善跨扫描与保留点面的方向。例如 y+10 mm 跨扫描比0.99977，但点面均值升至12.681 mm；x+20 mm 点面19.731 mm。故不能把任一扰动当作标定修正，也不能排除未建模的耦合外参/时间误差。结果：`extrinsic_probe_r208/sensitivity.json`；纯内存诊断，未输出新 PCD、未改生产标定。direct_visual_lidar_calibration 尚未编译运行，系统盘当时仅剩约1.1 GB，禁止在该盘继续大型构建或全段导出。
  - **r205–r208 审计与当前交付状态**：`experiment_audit_r208.json` 记录 r207 endpoint/node-v3 均为1,783,235点/32B、有限XYZ、`intensity/scan_id/point_id/timestamp` 与源完全一致且顺序不变；rko 三个80扫描同源云为1,783,187点，ID 与 correspondence 匹配，`a_pointtime.pcd` 在共同 ID 上逐坐标等于 E 基线。上述均为实验/审计云，不是彩色成品，不做体素降采样或空间去重，不覆盖 r164。本轮没有找到可通过保留点、跨扫描和官方NN共同门槛的新归位修正，因此不生成新的全段彩色成品；r164 保持既有交付，结论不得外推为所有连续时间LIO、视觉BA或全局PGO均无效。
- **Description**:
  - 实现灰度金字塔、FAST/GoodFeatures、KLT 跟踪、前后向校验、关键帧选择和多帧观测容器。
  - 实现 bearing/逆深度或 XYZ 地标、三角化、深度/视差/重投影质量、外点管理和训练/留出划分。
  - 实现多关键帧与地标的解析/自动差分重投影因子并接入 Batch BA；相机外参固定。
- **Acceptance Criteria Addressed**: AC-7, AC-6
- **Test Requirements**:
  - `rule` TR-7.1: 投影/反投影、畸变、三角化和重投影 Jacobian 单元测试通过。
  - `rule` TR-7.2: 合成多帧观测在噪声和 0/5/10/20% 外点下完成扰动恢复，外点处理和保留数量可追溯。
  - `rule` TR-7.3: 留出观测不参与求解，分别输出训练和留出误差；真实图像跟踪失败时输出无效原因。

## Task 8: 直接光度 Patch、Warp 与多帧 BA
- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 7
- **Description**:
  - 实现参考 Patch、双线性采样及导数、金字塔、平面辅助透视/仿射 warp、深度连续性和遮挡检查。
  - 实现 Gain+Bias 光度残差、鲁棒核、参考帧管理和单帧/多关键帧优化接入。
  - 固定观测集与训练/留出 mask，记录有效像素和拒绝原因。
- **Acceptance Criteria Addressed**: AC-8
- **Test Requirements**:
  - `rule` TR-8.1: 双线性采样导数、warp 坐标、图像边界和平面退化测试通过，光度 Jacobian 与有限差分一致。
  - `rule` TR-8.2: 合成增益/偏置、已知小运动和遮挡序列可恢复位姿/光度参数，遮挡区不产生有效残差。
  - `rule` TR-8.3: 输出训练/留出光度统计；真实数据训练 cost 下降不会自动写成几何改善结论。

## Task 9: 时空/外参标定精化
- **Status**: `pending`
- **Priority**: medium
- **Depends On**: Task 8
- **Description**:
  - 为 `T_ic/T_il` 和可选时间偏移建立局部参数块、先验、开关和 Jacobian；时间偏移通过轨迹/图像采样明确求导或使用经校验的数值微分。
  - 实现固定、单时间、单外参和受控组合模式，记录参数变化、Hessian 特征/相关性和可观测性。
  - 将标定版本传播到轨迹查询、投影和最终重建。
- **Acceptance Criteria Addressed**: AC-9
- **Test Requirements**:
  - `rule` TR-9.1: 各参数开关只开放指定变量，未开放块数值严格不变；合成小扰动可恢复。
  - `rule` TR-9.2: 外参/时间 Jacobian 和先验残差通过差分测试，输出相关性/信息量报告。
  - `rule` TR-9.3: 默认和 bright/retail profile 均不启用全自由度标定。

## Task 10: 回环、子地图与全局位姿图优化
- **Status**: `pending`
- **Priority**: medium
- **Depends On**: Task 6, Task 7
- **Description**:
  - 实现基于时间/空间候选和几何验证的回环检测接口、子地图描述和回环协方差/信息矩阵。
  - 实现 Ceres 全局 PGO、可选全局 BA、轨迹分段更新和地图版本号；保留失败/错误候选统计。
  - 真实数据无候选时输出空回环清单。
- **Acceptance Criteria Addressed**: AC-10
- **Test Requirements**:
  - `rule` TR-10.1: 合成重复路线的闭环误差经 PGO 降低，优化后所有受影响轨迹时间戳连续可查询。
  - `rule` TR-10.2: 相似但几何不一致的候选被拒绝，无回环时不添加随机或伪造约束。
  - `rule` TR-10.3: 地图版本与轨迹版本绑定，最终重建拒绝旧版本世界坐标缓存。

## Task 11: 优化轨迹重新去畸变、几何融合与 PCD 导出
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 4, Task 6, Task 10
- **Description**:
  - 保留 RawScan，按每点绝对/相对测量时刻和优化轨迹重新计算 `T_wl(t)`，生成新的 body/world 点及来源字段。
  - 实现扫描拼接、可选平面/Surfel 地图输出和 PCD writer；默认不做体素降采样、空间合并、统计去重或跨帧重复点删除。
  - 输出 initial/optimized 几何 PCD、逐扫描/总点数清单和 PCD 完整性校验。
- **Acceptance Criteria Addressed**: AC-11, AC-13
- **Test Requirements**:
  - `rule` TR-11.1: 合成旋转/平移扫描的逐点去畸变与解析真值一致，修改历史轨迹后重算结果随之变化。
  - `rule` TR-11.2: PCD 点数、字段、有限 XYZ、source ID 和原始点序保留测试通过，默认配置无降采样/去重。
  - `rule` TR-11.3: 输出文件重新读回成功，声明点数与实际载荷一致。
- **2026-12-14 追加证据**:
  - 新增按 `(scan_id, point_id)` 保序归并的同源点位移统计，避免缺位姿跳过导致数组下标错配；输出 common/initial_only/optimized_only、时间戳不一致及 mean/RMSE/median/p95/p99/max。
  - 缺位姿细分为 before_start/after_end/gap；保存 `initial_dense.tum` 和 `optimized_dense.tum`。
  - `geom12_audit_r11` 与 `fusion12_undistort_r19` 均输出 initial/optimized 各 2,060,152 点，同源集合一致、时间戳不匹配为 0；输入 2,904,000 点中缺位姿共 840,203，其中 383,556 因 TUM 缺口、456,647 因轨迹结束后；其余 3,645 点在旧 JSON 中尚未细分 nonfinite/range（后续报告已补字段）。未通过放大 gap 阈值人为增加覆盖。
  - `r11` 同源位移 mean 6.71 mm/RMSE 8.53 mm；`r19` mean 10.13 mm/RMSE 12.84 mm。该量是轨迹校正量，不是精度。
  - 新增乱序/跳过点配对 gtest；PCD 校验和既有读回测试通过。

## Task 12: 多视角颜色融合、Surfel 与可选网格
- **Status**: `pending`
- **Priority**: medium
- **Depends On**: Task 11, Task 8, Task 9
- **Description**:
  - 用最终轨迹、标定、原始图像和深度/可见性为每个点收集多视角颜色候选；实现遮挡、入射角、距离、清晰度、曝光、深度边缘和有效性评分。
  - 实现质量加权/鲁棒选择及颜色来源统计；不得跨几何边缘平滑，不做空间/体素颜色合并。
  - 输出彩色 PCD 和可选 Surfel；网格/TSDF 作为显式启用的独立阶段，默认关闭。
- **Acceptance Criteria Addressed**: AC-12, AC-11
- **Test Requirements**:
  - `rule` TR-12.1: 合成遮挡、深度边缘和曝光用例中，错误背景/低质量候选被拒绝，颜色观测可追踪。
  - `rubric` TR-12.2: 颜色融合质量；scale 1-5；1=无遮挡与质量评价，3=完整评分和有效彩色 PCD，5=鲁棒多视角融合及留出投影改善；threshold >= 3；证据为测试和真实/合成输出。
  - `rule` TR-12.3: 彩色 PCD 保持全部几何点及重复观测来源，RGB 字段完整，未用颜色滤波删除几何错误。
- **2026-12-14 输出证据**:
  - `e09_reconstruction/color12_undistort_r20` 输出全量 initial/optimized 几何各 2,060,152 点；1,743,027 点获得 RGB，颜色候选 105,151,313，mean_views 51.04。
  - `rgb_voxel_size=0`、无体素降采样、无空间去重；PCD 校验通过。
  - 深度缓冲遮挡、颜色来源/拒绝原因、Surfel/TSDF/网格仍未完成，因此 Task 12 不标记完成。
- **2026-12-14 全段彩色输出 `full64_color_r29`**:
  - 针对用户指出 `color12_undistort_r20` 仅为 12 s 局部结果，改用 `/home/ywj/slam_data/output/b_current_20261211/bright_current_full_gate8_r1/{pre,post}.sorted_dedup.tum`（640 位姿、64.696 s）重建完整轨迹覆盖范围；这是外部已有 FL2 split `d_b` 的 pre-visual 轨迹（manifest 明确录制 `/lio/fl2/pre_visual_odom`；旧文“Super-LIO”标签错误，已更正），不是独立 Super-LIO，也不是 E 全段 BA。
  - 输入 16,008,000 点，输出 initial/optimized 各 **14,738,287** 点；`skipped_before_start=229746`、`after_end=107954`、`gap=95981`、`missing_pose=433681`、`range=836032`、`nonfinite=0`。同源点集合一致，时间戳不匹配为 0。
  - `colored_map.pcd` 含 `x y z intensity rgb scan_id point_id timestamp`，实际二进制载荷和有限 XYZ 已独立读回校验；**10,681,583 点 RGB 非零**，4,056,704 点保持零值（未获得合格颜色）。
  - 668 张图像均去畸变一次；颜色候选仅取点时刻 ±1.0 s（`output.color_candidate_time_window_s`，默认 0=全部图像），候选 176,640,031、mean_views 11.985。无深度缓冲/几何遮挡验证，未着色原因尚未逐项归档。
  - `rgb_voxel_size=0`、无体素降采样/空间去重，保留跨帧重复源点。`post-pre` 同源位移 mean/RMSE 为 0.0559/0.0734 mm，仅是已有轨迹差，不是精度证据。
  - `full64_color_r26/r28` 为主动中止的未完成尝试，无有效 PCD，不得作为结果。性能改动预计算相机 `R_cw/t_cw` 并提前检查投影边界；`color12_perfcheck_r27` 几何 XYZ 与 r20 完全一致，RGB 因浮点边界/近似同分选择约 0.2% 点变化。
  - 另核对已有 FAST-LIVO2 全段 `/home/ywj/slam_data/output/b_fl2_native_compare_20261213/native_vio_bright_r2/all_raw_points.pcd`：9,210,630 点、RGB 均非零，是 FL2 成果，不是 E 输出。

## Task 13: 实验运行、归档、评价与对比工具
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 6, Task 11
- **2026-12-14 排查证据**:
  - 新增 run_context（输入 TUM、窗口、关键帧请求/接受/图像吸附、factor switches、TUM 审计、相机预处理和 PCD 合约）、visual_landmarks.json、实际 Ceres final gradient norm。
  - 轨迹比较脚本无隐式 Sim(3)；本轮 `ate_*` 字段仅表示优化轨迹相对同一份初始轨迹的平移差，不是相对独立真值的 ATE。
  - 新增 `--no-export-pcd` 仅供诊断；默认仍输出全量 initial/optimized PCD。
  - `imu_lidar12_audit_r18` 只有 4/5 个 IMU 区间加入优化，重力由首 0.5 s 比力估计、速度来自位置差分、bias 近零，final gradient norm 249.44；标记 `UNVALIDATED`，不得作为 IMU 精度收益证据。
  - 待办：完整 manifest 输入/二进制哈希、协方差与 validity 汇总，以及重复运行和独立参考实验。
  - 待独立 R3 复核的新发现：(N1) 视觉训练残差下降但中间帧留出未改善；(N2) PnP 相对 TUM 相机中心存在 cm 级差异，需独立复算外参/时间/尺度；(N3) IMU 初始化和 4 个成功区间未验证；(N4) Livox header/timebase/offset_time 未完成硬件级核验；(N5) 去畸变默认与 Bright 历史 FL2 `undistort_en:false` 不同，必须保留 A/B；(N6) 彩色仍缺真正深度缓冲遮挡。
  - 历史结果注意：`geom12_audit_r10` 误用旧 install 二进制；`r12/r13` 为去畸变前且无完整分层；修复前的 `geom12_r4`、`color12_r1`、`visualonly12_r7`、`fusion12_r8` 继续无效。
- **Description**:
  - 实现 run 目录、manifest、配置/标定复制、Git/编译器/Ceres/二进制信息、validity 和失败摘要。
  - 实现 trajectory/geometry/photometric/completeness 指标和 null 语义；仅在独立真值可用时计算 ATE，地图比较使用 SE(3)，禁止自由 Sim(3)。
  - 提供 `inspect_bag.py`、`compare_trajectory.py`、`compare_pointcloud.py`、`compare_projection.py`、`evaluate_experiment.py` 和实验矩阵。
  - 接入 Super-LIO/FL2 既有结果只读比较，不修改 D。
- **Acceptance Criteria Addressed**: AC-13, AC-14
- **Test Requirements**:
  - `rule` TR-13.1: 合成真值的 ATE/RPE、点面和完整性指标计算正确；无真值时输出 null/原因。
  - `rule` TR-13.2: run 清单字段完整，失败/中止/NOT_RUN 可区分，重复固定输入的观测摘要和数值结果一致。
  - `rule` TR-13.3: 实验矩阵明确 Bright/Retail/RTK/NTU/自采的 AVAILABLE、MISSING_INPUT 或 NOT_RUN，不生成虚假对比。

## Task 14: 合成端到端回归与人工扰动恢复
- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 8, Task 9, Task 10, Task 11, Task 12, Task 13
- **Description**:
  - 建立包含已知轨迹、平面、三维点、图像、IMU、逐点时间和回环的合成数据集生成/测试入口。
  - 执行 E01/E02/E03 对应的 SE3、IMU、LiDAR、视觉、光度、标定、PGO、重建和 PCD 全套回归。
  - 覆盖平移 1/3/5/10 cm、旋转 0.1/0.3/0.5/1°、外点和时间扰动的可观测子集；不把不可观测方向设为必须恢复。
- **Acceptance Criteria Addressed**: AC-4, AC-5, AC-6, AC-7, AC-8, AC-9, AC-10, AC-11, AC-13
- **Test Requirements**:
  - `rule` TR-14.1: 所有因子 Jacobian 和关键合成恢复测试通过，报告各方向误差、迭代次数和退化/不可观测说明。
  - `rule` TR-14.2: 一条命令完成 synthetic audit→optimize→reconstruct→evaluate，生成有效 run 和无降采样 PCD。
  - `rubric` TR-14.3: 测试覆盖与故障定位质量；scale 1-5；1=只测 happy path，3=覆盖主要数学链和异常输入，5=覆盖多尺度扰动、边界、外点、重复运行及回归证据；threshold >= 4。

## Task 15: Bright/Retail 真实数据适配与端到端验证
- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 3, Task 13, Task 14
- **Description**:
  - 使用本机 `/home/ywj/slam_data/livo_bag/Bright_Screen_Wall` 和 `Retail_Street` 完成审计、标定/时间核对及轨迹格式适配。
  - 优先复用与 Bag 时间戳匹配的现有 Super-LIO/FL2 TUM；若需新回放，只运行现有只读前端生成初值，不修改 A/B/D。
  - 先运行 5–15 关键帧固定观测窗口，再按资源扩展；保存失败阶段、统计和可复现命令。
  - 每次实际 LIVO 优化/重建后在 `/home/ywj/slam_data/output/e_YYYYMMDD/` 对应数据集目录输出 PCD，并校验。
- **Acceptance Criteria Addressed**: AC-14, AC-7, AC-11, AC-13
- **Test Requirements**:
  - `rule` TR-15.1: Bright 真实 Bag 审计完成，topic/时间/标定清单可追溯；Retail 若资源允许同样执行，否则记录原因。
  - `rule` TR-15.2: 至少一个真实窗口产生成功 run 或包含具体输入/跟踪/收敛原因的可复现失败 run；不得伪造改善。
  - `rule` TR-15.3: 若生成 PCD，提供绝对路径、点数和完整性校验，且 `rgb_voxel_size=0`、无空间去重；若未生成则明确说明。
  - `rubric` TR-15.4: 真实数据实验严谨性；scale 1-5；1=单次 cost 下降即宣称胜利，3=固定观测集、初值/外参/时间明确、训练与留出分开，5=多窗口/重复运行/独立几何或图像参考并报告不确定度；threshold >= 3。

## Task 16: 全量构建、回归与交付审计
- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 14, Task 15
- **Description**:
  - 以 Release 和 `BUILD_TESTING=ON` 干净构建 E，运行全部 ctest、CLI 和 Python 工具测试。
  - 检查默认配置、安装、导出依赖、PCD 规则、无 Super-LIO 链接、无 A/B/D 改动和无意外大文件。
  - 汇总已知限制、未运行数据集、真实结果和后续实验门槛。
- **Acceptance Criteria Addressed**: AC-1 至 AC-14
- **Test Requirements**:
  - `rule` TR-16.1: 构建和 ctest 全部通过，所有失败项均已修复或经用户批准转为明确未完成；证据为日志。
  - `rule` TR-16.2: 变更清单只含 E、规格文档和必要的根忽略规则；证据为 git status/diff 审查。
  - `rule` TR-16.3: AC-14 的真实数据与缺失输入状态如实汇总，没有 E10 superiority 伪结论。

## r210–r223 FL2 原生 body 对应、后验机制与保守混合实验（2026-12-15）

- **时间与坐标链已核实**：r197 的 1,783,187 个共同 ID 与 RKO 原始 `point_time_ns` 最大差 0.119 µs，排除点时间单位/整体 offset 错误。v2 为 IMU 后验位姿；`T_il=I,t=(0.04165,0.02326,-0.0284)` 与 r207 `/aft_mapped_lidar_to_init` 杆臂一致。FL2 `UndistortPcl` 将点反变换到本帧传播末端的 LiDAR 系，`curvature` 为相对 `prop_beg_time` 的秒×1000，且点按时间排序；发布世界点时再乘当前 `_state`。r206 `point_correspondence.npz` 的 `raw_xyz` 实际是原始局部点经 FL2 扫描末端位姿变换后的世界坐标，不是局部 raw p_l。
- **r210/r193 同源对应成功**：从 `/cloud_registered_body` 的 `xyz/curvature` 恢复绝对点时并匹配原始 ID；27 帧、737,631 个唯一源点，时间误差中位 58 ns、最大 256 ns。有效比较统一使用 v2 t1 末端，避免冷启动原点/yaw。完整世界坐标 alpha=1：保留点面约 13.77→12.98 mm、官方 NN 中位 5.71→4.73 mm，但跨扫描质心比约 1.343；不能直接替换。
- **r211 完整 LIVO 采集**：独立 domain 228、70–95 s 回放，265 个 body/LIO 节点、6,041,406 body 点，输出 `fl2_livo_body_r211/record` 与 `decoded_r211.npz`。r211 与 v2 相邻节点局部平移差中位约 7.6 mm、旋转约 0.071°，不是同一二进制/同一后验轨迹。匹配 77 节点、1,781,858 点；frame155 为两次扫描合并且 t0 推断错误，整帧排除，另排除 delta>0.2 m 和时间误差>1 µs，最终有效 1,760,427 点。有效 alpha=1：点面 13.515→12.051 mm、深度 15.108→13.695 mm、NN 5.586→3.720 mm，但跨扫描质心比 1.189。严格排除同一 LIO 节点参考后，46,153 个跨节点平面仍为 13.592→12.063 mm。
- **同运行对照**：在 r211 自身节点轨迹上，E 式逐点 Slerp/线性平移与 FL2 body 比较，点面 14.313→11.967 mm、深度比 0.889、冻结 pre80 SE3 后 NN 6.989→6.387 mm，跨扫描比 1.217。说明差异不只是两次运行轨迹不同，也来自逐点插值与 FL2 区间传播/后验锚定的差别。但连续 r211 自身世界轨迹经 pre80 固定 SE3 对齐后，相对 v2 的位置 RMSE 0.0735 m、姿态 RMSE 0.427°，E 基线点面 13.464→15.883 mm、NN 6.549 vs 5.643 mm，不能替换 v2 轨迹。
- **机制边界**：每节点 FL2-v2 平均刚性差的范数中位 14.86 mm、P90 25.58 mm。逐节点仅用训练点估计 mean/SE3 对齐后，大部分点面收益消失，说明全量改善主要来自节点后验/轨迹差而非可独立推广的逐点形状真值。时间加权 u/u²/smoothstep 可压低跨扫描扰动，但仍是经验权重。`image_state_odom` 与同戳 `pre_visual_odom` 在 r223 的 263 个共有节点上旋转/平移完全相同，不能作为 LIO 更新前状态；r223 仅保留为时序证据。
- **保守候选 r222（实验/审计，不是成品）**：`fl2_livo_body_r211/alpha0125_experimental/alpha0125_experimental.pcd`，1,783,235 点、32 B、57,063,760 B，SHA256 `a3088240cc93d35119160626e079c3da229255ac2e6cc849cf5536794c8d24f8`；1,760,427 个匹配点仅施加 12.5% 的 `FL2_v2_endpoint - E` 世界坐标差，未匹配点保持 E。源字段、顺序、时间戳完全一致，finite XYZ，无体素降采样/空间去重。
  - r211 全量评价（不同随机评价子集）：alpha=.125 点面 13.456→13.108 mm、深度比 .979、跨扫描中位比 .9968、NN 5.613→5.466 mm；alpha=.25 点面→12.791 mm、深度比 .961、跨扫描 1.0015、NN→5.343 mm。
  - r211 前/后 40 scans：alpha=.125 点面分别 13.228→12.949、13.558→13.148 mm，跨扫描 .9979/.9950，NN 5.359→5.240、5.960→5.739 mm。
  - r193 独立子集 alpha=.125：点面 13.815→13.441 mm、深度比 .9777、跨扫描 .9991。方向一致但幅度小。
  - 切向 proxy（官方 NN 邻域，非真值）：alpha=.125 法向位移中位 0.646 mm、切向 1.989 mm；alpha=.25 为 1.292/3.977 mm。沿墙/招牌切向可观测性不足，NN/平面改善不能证明真实点归位。
- **结论与禁止外推**：alpha=.125 只可称为保守实验候选/审计云，不得覆盖 r164、不得直接全段导出或重新染色成交付成品。尚未证明绝对 ATE、真实坐标归位或切向正确性；没有进行全段重建。r164 彩色成品 SHA256 仍为 `2f2c43fdd375b41644ad9601e7120e86c0f37abac1e6d63a3559d8bc043e67ef`。后续若继续，应先获得同一次运行真正的 LIO 更新前传播位姿/逐点 IMU 轨迹并做 body 恒等回放，或引入可约束切向的多视角/纹理/垂直结构证据；不要重复全局时移、整帧 ICP、BALM2、RKO 末端混合或盲目扩大 alpha 扫描。

## r224–r253 LIO 更新前状态、body 恒等回放与 v2 后验锚定（2026-12-15 深夜）

- **采集与失败边界**：r223 正常录制 body/post，但 `image_state_odom` 与 `pre_visual_odom` 在 263 个同戳节点完全相同，不能当作 LIO 更新前状态。r227–r229/r238 使用 `parity.trace_path` 后，逐输入 flush/点云 SHA 造成严重消费积压，r229/r238 的轨迹和 body 与正常 r223/r211 同戳数据不一致；这些 trace 仅作失败证据，禁止用于恒等或精度结论。r239 的 `/LIVO2/imu_propagate` 约 30 Hz 且 meta 全为空，插值缺最后 10–20 ms，不能精确复现 body。
- **临时只读插桩 r242/r244**：未修改生产源码或 a_current 安装；在 Windows Temp 的 `e_r242_fl2_lio_node.cpp` 增加 `/lio/fl2/r242_lio_propagated_odom`、`..._aux`，发布 `m.state_propagat` 的 R/p/v 与 bg/ba/g。复用 a_current 编译 flags/link.txt，仅重编临时 LIO 源及现有 recorder，ELF 和哈希在 `fl2_pre_pub_r242/`。r243/r244 均在完整录制后的退出清理阶段段错误；bag 数据完整，不得声称正常退出。r244 有 260 个 pre/aux、260 个 body 帧。
- **pre/post 修正量**：r243 的 263 个同戳节点显示，LIO 更新前传播态到后验的平移修正中位 5.51 mm、P90 12.85 mm、最大 31.70 mm，旋转中位 0.108°、P90 0.207°、最大 0.392°。这支持“区间点不应简单使用相邻后验线性插值”的机制判断。
- **body 恒等校验通过（限定首 15 个目标节点）**：从原始 `/livox/imu` 和 r244 的 pre R/p/v/bg/ba/g 复现 C++ `IMUpose` 与 backward 公式；IMU 正向积分先在 r229 的正常前缀达到位置约 4e-7 m、姿态约 1e-15°（但该 trace 后续异常，只用于验证积分代码）。r244 的 15 个连续节点、约 330,705 个匹配点，body 逐点中位误差 0.438–3.894 mm、P90 最大 7.346 mm、末端 20 ms 中位 0.115–1.446 mm；首 10 ms 受上一帧加速度近似影响，误差较大。积分末端与发布 pre-state 仍有 1.5–18.4 mm/0.03–0.41°差异，因此后续采用每帧单一 SE(3) 闭合，不能声称逐点公式达到浮点完全一致。
- **实现纠错**：NumPy 1.26 中 Python float 与 float32 数组相加会提升为 float32，绝对秒会损失数十秒精度；r230 的错误匹配已作废，r210 当时显式 float64，不受影响。正确做法是先把 curvature 转 float64，或直接计算 `round(t0*1e9)+rint(curvature_ms*1e6)`。r247 初版还把 v2 TUM 四元数误读为 `x[4:7]+x[3]`，造成米级错误；已修正为 `x[4:8]=qx qy qz qw` 并重跑，旧米级结果禁止引用。
- **r247/r251 物理轨迹候选**：对 80 个节点、1,783,149 个源点，按 IMU 分段计算 `T_pre(t)`，每帧用发布的 `T_pre(t1)` 做一次 SE(3) 端点闭合（仅消除积分漂移，不用点云 ICP），再以 `T_v2(t1) T_pre(t1)^-1` 替换世界后验；未匹配的 86 点保持 E。位移中位 14.84 mm、P90 34.21 mm、P99 56.11 mm。
  - 固定 k=40 kNN 口径（不与历史半径邻域直接比较）：点面 11.952→10.439 mm，改善比例 56.31%；法向深度均值 16.752→15.498 mm、中位比 0.938；跨扫描质心中位比 1.049、49.5% 邻域恶化>5%，节点边界/切向滑动仍未解决。
  - 严格排除同源扫描和同 LIO 节点参考，13,593 个跨节点平面：均值 12.453→10.851 mm，中位 8.441→6.702 mm，改善 57.82%。
  - 官方 PCD 局部包围盒 NN（13,009,702 个局部参考点、30,000 查询）：中位 5.637→3.783 mm、P90 27.878→23.570 mm、>5cm 7.407%→7.247%。NN 仅辅助，不是独立真值。
- **实验 PCD r253**：`fl2_pre_pub_r244/v2_pre_experimental/v2_pre_trajectory_experimental.pcd`，1,783,235 点/32 B/57,063,760 B，SHA256 `6b21d96913d683204c004a2fcdd84ccd18e3aad28f75af86f72d4e155d40446c`。1,783,149 点被修改，源字段、顺序、时间戳完全一致，finite XYZ，无体素降采样/空间去重。它是实验/审计云，不是全段成品，不重新染色、不覆盖 r164。r164 SHA256 仍为 `2f2c43fdd375b41644ad9601e7120e86c0f37abac1e6d63a3559d8bc043e67ef`。
- **下一步门槛**：若继续，应在同一正常运行中直接记录每段 `IMUpose` 的头 R/p/v/a/w 与末端 pre-state，消除首段加速度近似和 SE3 闭合；然后在独立 88–96 s 或另一数据段验证，并专门评价沿墙/招牌切向稳定性。当前不得据此声称绝对 ATE、真实点归位或全段优越性。

## r255–r267 全段 pre 采集、r256 反解与保守混合窗口验证

- **r255 全段 pre 采集**：临时 r242 ELF、domain 221、原 bag 0–136 s，录制 `/lio/fl2/r242_lio_propagated_odom`、`_aux`、`/aft_mapped_to_init` 各 1311 条；`fl2_full_pre_r255/decoded_r255.npz`，覆盖绝对秒 946685440.099–572.900（相对 440.099–572.900），中位间隔 99.85 ms，18 个 >150 ms 间隔、最大 200.49 ms。play/record 均 rc=0；LIO 退出清理结果以 `process_status.txt` 为准。r255 与 r244 是不同实时回放，世界坐标不可直接混用；仅使用 r255 自身 pre/aux、r164 几何和 v2。
- **r256 原始点反解通过**：r164 `initial_geometry.pcd` 共 29,408,784 点；从逐点 v2 位姿反解 `p_l=R(t)^T(p_w-p(t))-t_il`，与 r206 保存 raw 点的 19,761 个有效随机点比较，中位 0.533 µm、P90 1.047 µm、最大 2.708 µm。两个扫描因局部 NPZ 未保存而跳过。证明可直接从 r164 全段源几何恢复 raw 坐标，行号与 r206 correspondence 行号不是同一体系，跨文件必须按 `(scan_id,point_id)` 映射。
- **r258 实现核对**：新通用重放与 r247 常量版在共同源 ID 上中位差 0.61 µm、最大 6.65 µm。r247 的 `corr_row` 是 correspondence 行号，r258/r260 的 `row` 是源 PCD 行号；禁止直接按数组位置比较。新增 smoothD（闭合修正由 t0 到 t1 平滑）与 smoothDA（再把 v2 t0→t1 节点差平滑锚定）。smoothDA 节点首端与 v2 对齐，但未优于常量版，未采纳。
- **固定评价口径**：r261 直接按 r164 源行评价，固定 baseline k=40 邻域、排除同源 scan 和同 pre 节点的平面参考；不同采样数/seed 的平面绝对值不能跨 JSON 直接比较。官方 PCD 局部 NN 仅辅助，不是真值。
  - 80–88 s，r255：常量全量在 1,703,857 个修改点上平面 12.51→10.83 mm、官方 NN 中位 5.65→3.87 mm，但质心比 1.051；0.5 倍位移混合在独立采样集平面 14.18→12.96 mm、改善 61.25%、质心比 1.0055、恶化>5% 邻域 23.15%、法向深度比 .9494、NN 5.58→4.99 mm。
  - 88–96 s（未参与首轮选择）：常量全量平面 14.90→12.84 mm、NN 6.30→3.75 mm，但质心比 1.059；0.5 倍混合在另一固定采样集平面 16.58→15.15 mm、改善 60.23%、质心比 1.0036、恶化>5% 25.03%、深度比 .9507、NN 6.27→5.51 mm。0.25 倍质心比约 .9992、改善较小；0.75 倍质心比约 1.015。
  - 96–104 s：0.5 倍混合平面 15.78→14.56 mm、改善 60.27%、质心比 1.0012、恶化>5% 19.80%、深度比 .9676、NN 7.03→5.91 mm。该段官方参考覆盖/距离分布不同，P90 很大，禁止把 NN 数值与前两段直接横向解释。
- **解释边界**：0.5 倍方案是 `base + 0.5*(full_replay-base)` 的保守位移混合，不是精确 SE3 轨迹插值，也不等于全部真实点已归位；远距离大位移主要是小角度修正的距离放大，不能按 0.2–0.6 m 位移删除真实远点。三窗口结果不能代替全段分区/距离分层验证、切向真值或绝对 ATE。
- **重新着色接口准备**：正式 E 不支持读取外部修正几何；已在 Windows Temp 复制 `e_mapping.cpp` 并增加临时 `--optimized-pcd`，按 `(scan_id,point_id,timestamp)` 一一匹配后替换优化点世界坐标，相机轨迹仍为 v2，再走原多视图选择/补色。正式源码和 build 未改。窗口导出曾误继承全段 PCD `POINTS/WIDTH` 头，已修正并重加 payload 长度校验；该次试跑在数量检查处失败，未生成交付云。

## r267–r275 全段保守几何、重新着色与交付审计

- **全段重放 r267**：从 r164 全段 `initial_geometry.pcd` 的 29,408,784 点反解 raw，使用 r255 自身 pre/aux 与原始 IMU，`--max-gap .205`，常量 SE3 端点闭合 + v2 t1 锚定。输出 `fl2_full_pre_r255/r267_constant_full.npz`，28,946,058 点更新，1310 个节点记录，无跳过 gap；其余 462,726 点为首尾/覆盖不足并保持 r164。
- **全段几何 r271**：采用三窗口一致的 `alpha=.5` 世界位移混合 `base+.5*(full-base)`，不是精确 SE3 插值。`full_v2pre_a050_r271/initial_geometry.pcd` 为 29,408,784 点、941,081,342 B，SHA256 `2103a8667b9097c0b2b380492a8230cb3f0a681b510451e7a3c1cdc5e1d99c72`。源顺序、intensity/scan_id/point_id/timestamp 完全一致，finite XYZ，无体素降采样、空间去重、离群删除或补洞。更新点位移中位 6.166 mm、P90 17.857 mm、P99 35.741 mm、最大 468.892 mm（远距小角度放大，未按位移删点）。
- **全段评价 r269/r273**：全段均匀 300k 抽样的严格跨节点平面 15.623→14.570 mm，改善比例 58.36%；官方局部 NN 中位 5.857→5.100 mm、P90 57.708→54.841 mm（仅辅助）。另按 17 个 8 s 区块、每块最多 60k 点做稠密评价，71,591 个严格平面加权均值 15.769→14.744 mm；16/17 区块均值下降，起点 437.5–445.5 s 基本持平 9.5248→9.5258 mm（该块仅 71.3% 点更新，不能宣称每点改善）。区块质心比中位 1.00110、范围 .99969–1.00366；法向深度比中位 .96495、范围 .93850–1.00083。证据在 `fl2_full_pre_r255/r269_full_metrics.json` 与 `r273_block_metrics.json`。仍无切向真值或独立绝对 ATE。
- **小窗重新着色试跑 r266/r270**：bag 相对起点由最早传感器头确定；528–536 绝对秒对应 `--start 90.500489 --duration 8`，E 对窗口内 scan 重新编号，仅试跑副本映射局部 scan_id。最终 1,746,485 点全部匹配，优化 XYZ 与外部文件逐浮点一致，ID/时间一致，1,455,201 点非零 RGB。临时接口和校验有效；全段不重编号。
- **全段重新着色 r272**：新 run `color_full_v2pre_a050_r272`，临时 ELF SHA256 `459783944c6d3380b635b232e75eef68395c7fdf1d11d222cbbba0640a24b78a`，v2 相机轨迹、r162 颜色参数、1355 张去畸变图，rc=0，约 30 min。29,408,784 点中 24,290,067 点着色（primary 22,502,121 + fill 1,787,946），5,118,717 点未着色；未复用旧 RGB。`colored_map.pcd` 1,058,716,488 B，SHA256 `5b567f00dc2c9565d1ebc93ef31781b9003556c35d331f6dab45594a1efbed4b`。
- **最终交付审计 r274**：`maps/colored_only_xyzrgb.pcd` 24,290,067 点、16 B/点、388,641,280 B，SHA256 `5a73f76b8817b0051e72291d1fd5e11e66bce277640606c506a183c58a0db44b`。逐块验证 XYZ 与 r271 完全相同、scan/point/timestamp 相同；colored-only 是全字段地图非零 RGB 行的精确打包过滤，finite XYZ、无零 RGB、无体素/去重。报告：`color_full_v2pre_a050_r272/evaluation/final_delivery_audit_r274.json`。r164 彩色 SHA256 复核仍为 `2f2c43fdd375b41644ad9601e7120e86c0f37abac1e6d63a3559d8bc043e67ef`，未覆盖。
- **视觉巡检 r275**：`color_full_v2pre_a050_r272/view_previews/compare_off{5,45,80,105,125}.jpg` 为 r164/新图同视角对比；五视角未见明显新增撕裂、缺面或颜色异常。仅人工渲染巡检，不是精度证明。
- **交付定性**：可交付的是“全段保守几何修正 + 重新着色的实验性地图”，不是已证明所有散乱真实点都精确归位的真值成品，也不是绝对 ATE 结论。r164 继续作为未改动基线；若需严格生产版，应把临时外部几何输入能力正式评审后合入，并补充切向/多视角独立验证。
- **2026-12-16 真值口径更新（用户指定）**：Retail 包以 FL2 为真值。轨迹评价统一使用 `/home/ywj/slam_data/pcd/retail_street_livo_official/retail_street_livo_poses_v2.txt`，地图评价使用对应 FL2 官方参考地图；后续不再将其仅标为“辅助参考”或笼统报告“无真值”。该指定不改变审计闭环：r164 与 r271/r272 的逐点重建已经使用 v2 位姿/锚定，不能再把相对 v2 的零轨迹差或由其派生的 NN 改善称为独立 ATE 或逐点真值证明。对未参与 v2 构建的 LIVO/LIO 估计，可按 FL2 真值报告 ATE/RPE；地图仍须保留同源轨迹、覆盖/密度差异和切向可观测性说明。此条仅更新评价基准与记录，不重跑全段着色、不修改已交付 PCD 或其 SHA-256。

## r276 阶段一：外部几何接口正式化与 FL2 评测固化

- **`--optimized-pcd` 已进入正式 E 源码**：新增 `applyExternalSourcePcd`（`reconstruction/optimized_deskew.*`），按 `(scan_id,point_id,timestamp)` 完整键匹配，不依赖行号；支持任意行序、字段偏移和 RGB 附加字段，校验 binary PCD 的 `WIDTH/HEIGHT/POINTS`、载荷长度、尾部字节、字段类型、重复/缺失 ID、时间戳与有限 XYZ。所有行验证通过后才提交，失败时目标坐标不变。`--scan-id-map` 接受显式 JSON `global/external -> selected local`；无映射时必须 identity，禁止猜测固定偏移。`pcd_validation.json` 与 `run_context.json` 记录几何来源、匹配数、映射方式和容差。
- **构建与测试**：Release + `BUILD_TESTING=ON` 成功，CTest **8/8 通过**（7 个 C++ 测试程序 + Python `test_trajectory_metrics.py` 5 项）。新增乱序匹配、显式映射、错误时间戳/重复 ID/NaN/数量不足回滚、缺失映射拒绝等回归。Kabsch 固定尺度 SE(3) 实现经已知旋转/平移合成测试纠正为列向量 `R=V D U^T`；不使用自由 Sim(3)。
- **真实窗口验证**：复用 r266/r270 的 80 scans、8 s、1,746,485 个有效点，正式 CLI 的 identity-local 与显式全局→本地映射均 rc=0、全部匹配，输出 `optimized_geometry.pcd` XYZ 与外部窗口文件**逐 float 完全一致**，scan/point/timestamp 不变。错误映射、无映射全局 ID 误用均失败。证据：`retail/e09_reconstruction/pcd_interface_r276/real_window_verification.json`、`interface_r276_{mapped,identity_local}/evaluation/pcd_validation.json`。未重跑全段着色。
- **FL2 评测工具**：`compare_trajectory.py`/`trajectory_metrics.py` 输出平移/旋转 ATE、1 s RPE、时间覆盖、匹配数、SE3/none、参考 profile 与 `estimation_provenance`；`compare_pointcloud.py` 固化评价-only 随机抽样 seed、P90/P99/>5 cm 和同源标记；`aggregate_evaluation.py` 汇总重复运行均值/中位/总体 std/min/max，缺失指标不伪造。`evaluate_experiment.py` 不再笼统写“无真值”。
- **现有轨迹实测（未做原点 SE3 对齐）**：独立 Super-LIO r130 对 FL2 v2 匹配 1308 位姿，ATE 平移 RMSE **1.8844 m**、中位 **2.2725 m**，旋转 RMSE **1.1160°**；1 s RPE 平移中位 **0.01726 m**、旋转中位 **0.11317°**。这些是该次运行与 v2 的直接世界坐标差，包含原点/漂移，不代表多轮统计或算法优劣。r196 局部 LiDAR BA 的 dense 轨迹因初值来自 v2，报告 RMSE 约 **1.267 mm**，标为 `fl2_v2_used_for_reconstruction`，不得称为独立 ATE。证据：`retail/evaluation/truth_r276/`。
- **地图报告与资产哈希**：r269 的 300k 抽样 FL2 地图 NN 已规范化为 `r271_vs_fl2_map_from_r269.json`，候选中位 **5.100 mm**、P90 **54.841 mm**、>5 cm **10.187%**；仅同源一致性，不是独立逐点真值误差。`critical_assets_sha256.json` 复核 r164 `2f2c…e67ef`、r272 colored-only `5a73…db44b`、r272 full `5b56…bed4b`、r271 `2103…9c72` 等，均与历史一致。磁盘约 23 GB 可用；**未删除/移动 r205–r275 或其他 agent 文件**，归档清理仍需单独清单与授权。
- **阶段一边界**：正式接口、自动测试、真值口径和关键哈希已具备；尚不能宣称“全部临时产物归档完成”或 R3 通过。下一步进入阶段二：IMU 初始化/单位/边界、连续时间、固定观测集消融与 E01–E03 合成恢复门禁。

## r276–r279 阶段二：IMU/冻结消融工程修正与首轮结果（门禁未通过）

- **IMU 接线与诊断**：`LocalBundleAdjuster` 新增 `imu_initialization`、`imu_bias_linearization`，写入 `optimization_summary.json`；记录重力来源/样本数、首速度来源、bias 来源、最大首末 bias 变化和超过 0.5 阈值的区间数。重力估计现在使用首 0.5 s 平均 `acc-ba_front`，不再把已知首帧加速度零偏当成重力。新增 `ImuBaIntegration.OptimizerWiresRangeFactorsAndDiagnostics`，覆盖完整优化器参数块、8 个状态量、区间成功/缺末端失败与真值恢复。C++/Python CTest 仍为 **8/8 通过**。
- **首速度修正**：图像吸附后的速度重算同时用首个前向区间填充 `states[0].v`，不再把首速度无意固定为零；后续状态仍为相邻位置差分。该修正只改变 IMU 初值，不改变 LiDAR/视觉观测。
- **关键帧/holdout 修复**：显式 `--keyframe-times` 现在也允许在 60 ms 内吸附到真实图像；同一图像不重复分配。旧逻辑在 1 s KF 间隔下因“距所有 KF <0.35 s”过滤掉全部默认 holdout。新逻辑为每个相邻区间选择最接近 1/3、2/3 的非 KF 图像（120 ms 容差），r278/r279 得到 **16 张 holdout、5,635 条观测**。r276 的 0 视觉观测/0 holdout 与 r277 的 0 holdout 均为无效对照，不参与精度排名。
- **冻结消融入口**：`optimize --frozen-ablation` 对同一前端 attachment 和同一 `BaInput` 复制后依次运行 `lidar`、`visual`、`lidar_visual`、`lidar_visual_imu`；固定 state 0/1 消除单目尺度规范，不使用弱轨迹先验，输出共同 `evaluation/reprojection_observations.csv`、轨迹、IMU 诊断与 `<run>_ablation_summary.json`。默认非消融路径行为保持单变体。数值诊断可用 `--no-export-pcd`；正式新轨迹若交付仍须另出无降采样 PCD。
- **r279 同一 80–88 s 窗口结果**：9 KF、1109 landmarks、3388 训练观测、231782 LiDAR 关联、1664 IMU 样本；四变体共享同一观测集合。初始 holdout RMSE/中位为 **5.1954/1.1235 px**。
  - LiDAR：优化后 **5.1990/1.1700 px**，配对平均增量 **+0.0339 px**，仅 44.1% 改善；cost 2150.69→2039.10。
  - Visual：**5.1803/0.9571 px**，配对平均 **−0.2028 px**，61.6% 改善；训练 RMSE 0.9676→0.3182 px，但 `optimized_pose_initial_landmark` holdout RMSE 为 **13.902 px**，说明位姿/地标耦合很强，不能把最终地标误差下降直接解释为轨迹更准。
  - LiDAR+Visual：**6.0837/0.9853 px**，配对平均 **−0.0988 px**、53.7% 改善，但 RMSE 尾部恶化；cost 3734.26→2447.96。
  - LiDAR+Visual+IMU：**6.1268/0.9866 px**，配对平均 **−0.0966 px**、53.6% 改善；8/8 IMU 区间成功，最大 `|dbg|≈1.0e-5 rad/s`、`|dba|≈1.34e-3 m/s²`，未触发重积分阈值。与无 IMU 差异很小，不能宣称 IMU 有净收益。
  - 相对 v2 的局部 dense 轨迹差（同源参考，**不是独立 ATE**）：LiDAR RMSE **1.239 mm**、Visual **46.687 mm**、LV **3.557 mm**、LVI **3.629 mm**，旋转 RMSE 分别约 **0.0115/0.0578/0.0275/0.0279°**。
  - 证据目录：`retail/e04_geometry_ba/frozen_r279_{lidar,visual,lidar_visual,lidar_visual_imu}/`，汇总 `frozen_r279_ablation_summary.json`、`frozen_r279_paired_holdout.json` 和各 run 的 `evaluation/ate_vs_fl2.json`。
  - **PCD 已输出并校验**：由各变体保存的 dense TUM 重新去畸变，在 `retail/e09_reconstruction/frozen_r279_{lidar,visual,lidar_visual,lidar_visual_imu}_geometry/maps/` 各生成 `initial_geometry.pcd` 与 `optimized_geometry.pcd`，每个 **1,783,189 点**，同源集合一致、finite XYZ、`rgb_voxel_size=0`、无体素降采样/空间去重；本轮未着色。汇总：`e09_reconstruction/frozen_r279_geometry_pcd_audit.json`。
- **合成 E02 三档**：r276 small/medium/large 的位置 RMSE 分别 **5.044→1.668 mm、15.133→5.003 mm、25.222→8.339 mm**，均 report_ok、700 LiDAR+420 visual 残差并输出 640 点 initial/optimized PCD。新增逐 KF XYZ/旋转误差与可观测性警告。该场景仅一面墙+单目地标，存在不可观测切向/规范方向；cost 可近零而整体 RMSE 不趋零，因此这些数值不是完整 6-DoF 恢复通过，也不是 E01/E03 全套通过。
- **阶段二判定：保持 in_progress，不进入阶段三验收**。当前只有一个真实窗口、一轮有效结果，且联合方案 holdout RMSE 与纯 LiDAR 中位未稳定改善。下一步应：① 保存/复用真正冻结的 `BaInput`，避免每轮重新前端；② 在 88–96、96–104 s 复现并增加重复运行；③ 优先分解 `optimized_pose_initial_landmark` 的位姿/地标耦合与高 RMSE 尾部，检查异常轨道和 dense 校正边界；④ 首速度改用局部轨迹/IMU 一致性估计，重力初始化只在静止/低动态段或直接使用既有可靠状态；⑤ 再决定是否需要 exact reintegration 多轮求解。未达到“跨窗口稳定、可重复、共同样本与几何协同改善”前，不启动光度/标定精化作为默认主线。

## r280–r321 冻结重放、外参纠错、深度先验与三窗口门禁

- **冻结输入**：新增 `frozen_ba_input.hpp/.cpp`、`--save-frozen/--frozen-input`、`--variants/--max-iterations/--reprojection-sigma/--freeze-landmarks/--freeze-poses/--min-train-observations`。保存状态、全部地标及 train/holdout 观测、LiDAR、IMU、光度 patch/PNG、dense 轨迹、完整标定和配置；重放不读 bag、不跑 KLT/平面关联。schema 校验 ID、图像、数值、dense 时间与外参。新快照保存精确 `rotation_row_major`，旧四元数快照保持兼容。
- **跨窗口结果（旧零 T_il，仅作错误标定对照）**：r280 80–88 s 初始 holdout RMSE 5.1954 px，LiDAR/Visual/LV/LVI 优化后 5.1990/5.1803/6.0837/6.1268；r285 40 个稠密 KF 的 Visual 达 31.9134 px，证明纯视觉深度/规范漂移。r291/r292 88–96、96–104 s 初始 3.0412/1.1791 px，LV 后 3.0525/1.1888 px。统一 `stage2_cross_window_summary_r297.json` 为 `gate_passed=false`。合成扰动恢复只在单墙/单目规范下部分可观测，不宣称完整 6-DoF 精度。
- **P0 外参纠错 r310–r315**：发现 r280–r309 的 `T_il` 实际为零，原因是 E 配置没有 `extrinsic_yaml`，不是官方 Retail 外参为零。官方 `config/retail_fl2.yaml` 为 `T_il=[0.04165,0.02326,-0.0284]`、R=I。新增 `retail_imu_lidar_extrinsic_r310.yaml` 与正式 `config/retail_fl2_calibrated.yaml`，重新生成三窗口。v2 写出的是 IMU 原点，无需轨迹原点转换。修正后初始 holdout RMSE：r313/r314/r315 = **3.9422/3.2534/1.2167 px**；普通 LV 优化后 **3.8731/3.1908/1.2883 px**。旧 IMU 无收益结论不得沿用为正确外参结论。
- **全量 LiDAR 深度归因 r305–r309**：使用未降采样 `initial_geometry.pcd`（不是平面关联子集）投影到训练相机，3388 条观测全部在 6 px 内找到 LiDAR 点，中位深度差约 0.142 m、64% 在 0.2 m 内。异常地标 2287/2426 的视觉深度约 0.46/0.66 m，而对应表面约 8 m；5770 约 24 m 而表面约 8 m。证明单目错误深度是重要尾部来源。r306 为 1085 个地标生成多视角一致初值，r309 增加默认关闭的一维 `MetricDepthFactor`，只约束参考相机 z，不增加横向伪约束；快照保存 kf/z/sigma，Huber delta=2。
- **三窗口深度先验 r317–r320**：固定规则为 3 px 邻域、局部至少 3 点、两视角世界点一致（max(0.30 m,5%z)），sigma=max(0.50 m,5%z)，仅训练视图生成。r319 保留原地标初值以隔离残差作用，先验数 892/1006/823。共同 holdout 样本 5089/6490/7060；LV 普通优化 RMSE 3.8731/3.1908/1.2883，加深度后 **3.8905/3.1777/1.2713 px**；深度相对普通 LV 的 RMSE 增量 **+0.0174/−0.0131/−0.0170 px**，平均误差增量 **+0.0028/−0.0082/−0.0044 px**，方向不一致。`r320_stage2_paired_summary.json` 最终 `gate_passed=false`。IMU 与无 IMU 仍几乎相同，但仅代表修正外参后的当前初始化/因子实现。
- **PCD**：r316 与 r321 三个窗口均输出无降采样 initial/optimized 全量几何；r321 点数 **1,783,189 / 1,766,669 / 1,710,396**，finite XYZ，source 顺序与 `(scan_id,point_id,timestamp)` 逐行一致，SHA 已入 r338 清单。
- **阶段二结论**：工程归因和标定纠错已完成，稳定精度收益未证实。不能进入“联合优化已验收”的默认全段应用；后续光度/标定/PGO/表面均按实验/受控验证处理。

## r322–r326 阶段三：光度合成验收、真实 patch 审计与数值外参骨架

- **光度修复**：真实参考 patch 改为与优化器一致的连续双线性坐标，消除约半像素中心偏移。新增多 patch 纹理平面位姿恢复、固定几何 gain/bias 恢复、遮挡/越界零信息测试；`test_photometric_ba` 全部通过。这些是合成因子/求解器验证，不是真实 photometric accuracy。
- **真实 r324**：80–88 s、正确 T_il 下生成 **1904 个 photometric residual blocks** 和 7 张目标图像 PNG，不再为 0。初始 patch 灰度 RMSE 中位 **19.93**、P95 **58.88**，634 块参考纹理梯度指标 <5；20 次迭代未收敛。视觉＋光度与 LVI＋光度的 holdout RMSE 分别约 **4.3193/4.3060 px**，相对无光度对照恶化，未采用。
- **数值标定**：`CalibrationRefiner` 从报告桩改为接收 `BaInput`，实现单块 Camera–IMU 重投影/LiDAR–IMU 平面 Ceres 求解、6×6 数值信息、特征值/条件数、相关性、步长与训练 RMSE。合成多姿态相机外参恢复通过。组合模式和时间偏移明确拒绝/保持 fixed；时间精化仍需连续轨迹。时间戳 holdout 尚未接入 dense 插值，因此即使局部信息/步长通过，`allowed=false`、`adopted_for_future_reconstruction=false`，不自动回写。

## r327–r330 阶段四：真实 ICP 回环验证与两闭环 PGO

- **候选与验证**：v2 轨迹存在大量 >30 s、<3 m 的重访，但只能用于候选。新增 `verify_loop_candidates.py`：从源 PCD 按 scan_id 构建局部子图，计算配准体素/法向（仅配准预处理），point-to-plane ICP，检查 fitness/RMSE/修正量/6D 信息退化，输出逐候选审计和 SPD 对角块平方根信息。方向明确为 ICP `T_to_from` 求逆后写入 PGO `T_from_to`，C++ 增加非平凡相对位姿零残差方向测试。
- **真实四候选 r329**：`(40,1313)`、`(265,1207)` 接受，`(455,1072)` 因 RMSE 拒绝，`(1,1336)` 因子图覆盖不足拒绝。两接受项的 fitness 约 0.71/0.72、RMSE 约 0.10 m；完整审计在 `retail/evaluation/r329_loop_verify/verification_audit.json`。
- **PGO r329**：1351 states、2 accepted loops、11 iterations、cost 0.00121076、ok=1。相对输入 v2 的轨迹位移中位 **13.32 mm**、最大 **25.03 mm**，旋转最大 **0.2615°**；自参考 ATE RMSE **15.91 mm**。输入和参考均为 v2，这只是 PGO 改变量，不是独立 ATE 或精度提升。**尚未做 PGO 后全量重去畸变/全段地图一致性验收**，因此阶段四不得标为最终通过。

## r331–r335 阶段五：颜色溯源与可选表面

- **逐点颜色溯源**：`WorldPoint` 新增 selected camera/frame/stamp/uv/depth/score/path；best/nearest/medoid/fallback 与宽窗口补色均完整复制。新增 `color_provenance` 固定 72 B 记录，与 PCD 行序一一对应，JSON 记录字段偏移、相机表和计数；不修改 PCD schema，不为旧地图伪造视图。
- **真实 r332**：80–82 s、440,085 点，彩色 **347,564**、无色 **92,521**，全部记录扫描通过，camera index/image stamp 一致、UV 有界、深度为正；彩色 PCD finite XYZ、RGB 非零数与溯源一致、source key 完整，无体素/空间去重。r272 等旧结果没有逐点 view ID，只能保留已有颜色统计并标记溯源不可恢复。
- **表面 r335**：新增 `reconstruct_surface.py`，从同一彩色 PCD 生成 Poisson mesh 与 surfels；计算体素/法向仅用于派生表面。合成平面测试通过且源 PCD SHA 不变。真实窗口输出 **85,237 vertices / 170,034 triangles** 和 115,534 surfels，带顶点色；仅是派生几何，不替代原始 PCD，也无独立精度验收。

## r336–r338 阶段六：重复性、资产完整性与 R3 证据收口

- **Bright 重复**：正式配置 `config/bright_screen_wall_smoke.yaml`，相同 8 s 起、12 s、6 KF、LiDAR＋视觉，两次独立读包的 6 个位姿逐值一致，cost 6126.30198751549→5406.148020821429、683683 LiDAR/26 visual 残差一致。报告 `bright/evaluation/r336_r337_bright_repeatability.json`；只是兼容性/短窗重复，不是跨数据集精度证明。
- **测试与安装**：最终 Release + `BUILD_TESTING=ON`，CTest **12/12 通过**（9 个 C++ test executable、轨迹/PCD/回环 Python 测试）。新增脚本与 config 纳入安装。未提交 git、未删除实验、未重跑全段着色。
- **关键哈希 r338**：r164 full `9dd6…f750`、r271 `2103…9c72`、r272 full `5b56…ed4b`、r272 initial `361d…d6ac` 均与历史一致。`retail/evaluation/r338_critical_assets_sha256.json` 同时记录本轮三窗口 PCD、r332 彩色/溯源、r335 mesh、r320 配对统计、r329 回环/PGO 和 Bright 重复报告。
- **R3 判定：blocked，不是六阶段全部验收完成**。已完成阶段一接口/评测、阶段二工程与门禁实验、阶段三/四/五的受控实现和有限真实验证；未满足：稳定联合精度、真实光度收益、时间/外参独立 holdout 自动采用、PGO 后全量重去畸变、完整旧图颜色溯源、表面独立精度、更多数据集与独立真值/多轮统计。归档删除仍需逐项清单和明确授权。

## r339–r346：PGO 全段重去畸变、回环留出与审计增强

- **窗口默认值纠错**：r339 仅重建前 **20 s / 4,020,662 点**，原因是 `--max-scans 0` 不关闭默认 `--duration 20`；已在该 run 写入 `VALIDITY_NOT_FULL_SEQUENCE.json`，不得称为全段。全段必须显式 `--duration 0`。
- **r340 全段**：使用修正外参的 `retail_fl2_calibrated.yaml`、v2 initial 和 r329 PGO optimized TUM，覆盖完整 bag；输出 initial/optimized 各 **29,400,720 点**。原始输入 32,520,000，range 跳过 3,038,848、轨迹起点前跳过 80,452；无 gap/after-end/nonfinite。较 r272 的 29,408,784 少 8,064，不能宣称与 r272 全段 source 完全相同。未重新着色。
- **审计工具**：`audit_colored_pcd.py` 新增全量 row-wise XYZ 位移分位数/阈值和 TUM 点时间覆盖分类；source key 比较改为逐块整数/时间原始 bit 精确比较，NaN 时间也不会误判相等。新增合成测试，CTest 保持 12/12。
- **跨 run 比较失败留证**：r342 将 r272 与 r339 按位置直接比较，发现 4,017,033/4,020,662 行 source key 不同，坐标差达到米级；该报告已标记 `valid_for_geometry_or_extrinsic_claims=false`。跨版本必须按 source key 对齐，不能按 PCD 行号。
- **PGO provenance**：r341 修正 `same_source_v2_pgo_self_reference` 未识别为同源的问题；数值不变，optimized 相对 v2 自参考 ATE RMSE **15.9066 mm**，报告明确非独立精度。r343 修正新增回环评价的 `T_from_to=T_w_from^-1 T_w_to` 方向及测试；两训练边平移 RMSE **23.486 mm→0.0697 mm**、旋转 **0.3045°→0.000252°**。这只是同一 ICP 测量的图内拟合。
- **回环留出 r344**：每次仅用一条边优化、另一条留出。held-out 边平移误差分别 **27.689/31.151 mm**、旋转 **0.4302°/0.4126°**，相对初始对应边没有实质改善；当前两条局部边不能证明跨回环泛化或全局一致性，门禁未通过。

## r345：合成端到端链

- `e_mapping synthetic` 现在写出 `trajectory/truth.tum`、`initial.tum`、`optimized.tum`；新增 `run_synthetic_regression.py` 串联 optimize、known-truth TUM 评价和无降采样 PCD 审计，拒绝覆盖已有 run。
- small/medium/large 三档（8 KF、640 点/云）均完成：source order 精确、XYZ 全有限、`rgb_voxel_size=0/voxel_downsample=0/spatial_dedup=false`，位置 RMSE **5.044→1.668 mm / 15.133→5.003 mm / 25.222→8.339 mm**，旋转 RMSE **0.02482→0.01237° / 0.07446→0.03712° / 0.12410→0.06187°**。
- `pipeline_passed=true` 仅表示合成流程与当前可观测子集；`accuracy_acceptance_passed=false`，不得替代真实独立参考或完整 6-DoF 可观性验收。

## r347–r357：NTU eee_03 独立 Leica 窗口与窗口 origin 修复

- **数据可用性**：eee_03 有 `/os1_cloud_node1/points`、`/imu/imu`、`/left/image_raw`、完整 Leica prism GT，以及同次 Super-LIO `ntu_off_r1/lio.tum`（SHA256 `a9cbb829…56a71`）。E 可直接读 raw Image/PointCloud2。eee_01 缺同次初值；RTK construction_seq2 有 16 个控制点和 IMU TUM，但 E 不支持 compressed image，且轨迹需 base/ENU 转换，均不能冒充 dense 独立 ATE。
- **重要窗口 bug**：旧 `DatasetReadOptions` 以所有 topic 的最早 header 为相对起点。NTU IMU 比首帧 LiDAR 早约 60 s，导致 r348 请求 60–68 s 实际跑 0–8 s。已改为最早有效 LiDAR header（无 LiDAR 才回退其他传感器），在 manifest/run_context 写入 origin/requested absolute start，并在 optimize 对 start>0 的首帧执行 0.5 s 一致性断言。r348 与 r349 全段 dense-TUM 报告已标记不得作为 60–68 s 或局部 ATE 结论。
- **真正 r350 窗口**：absolute **1609060394.8517–1609060402.7577 s**，9 KF、80 scans、1,310,720 点/云；source order 一致、点时间轨迹覆盖 100%、无降采样。共同 2,971 holdout 像素 RMSE **8.1812→4.3973 px**，但 20 次迭代未收敛。
- **独立 Leica paired 评价**：新增 `evaluate_ntu_prism.py`，使用估计姿态做 body→prism 补偿、严格 GT 范围、两侧 ≤0.1 s 插值、scale=1 SE3，不做 auto time shift；初值来自 Super-LIO，所以仍不是 origin-independent/E-from-scratch ATE。72 个共同关联样本：
  - LVI r350：initial 独立对齐 **5.595 cm**，optimized **9.068 cm**；共用 initial 对齐 **13.332 cm**。
  - visual-only r352：optimized 独立 **12.394 cm**，共用对齐 **14.853 cm**。
  - LiDAR-only r352：optimized 独立 **5.927 cm**，共用 **5.934 cm**，仅约 +3.3 mm；20 次未收敛。
  - 这些结果全部 `gate_passed=false`。像素改善与训练 cost 下降不能抵消独立轨迹退化。
- **姿态/地图变化**：r350 窗口轨迹改变中位平移 **0.144 m**、最大旋转 **2.703°**；visual-only 最大平移 **0.311 m**、最大旋转 **2.589°**；LiDAR-only 中位平移 **7.0 mm**、最大旋转 **0.197°**。视觉/LVI optimized 地图点最大位移约 **6.19/6.43 m**，LiDAR-only 最大 **0.348 m**。Leica GT 无姿态，位置 ATE 不能证明姿态正确。
- **残差结构 r354**：训练观测在同批三角化/优化后 RMSE 很低；holdout 大误差集中于少数晚期/边缘帧，不能把总体像素改善解释为全局轨迹精度。当前视觉尺度/跨帧约束、时间和外参仍未通过独立门禁。
- **平面关联接线纠错**：`plane_neighbors` 曾被读取但从未使用，有效实现一直是单 voxel；`point_stride=2` 曾硬编码。新增 `optimization.lidar_point_stride`（默认 2，冻结输入缺省回退 2），并在每次 scan 诊断写出实际 stride、effective neighborhood=0、legacy `plane_neighbors` ignored、range/reference 选项。没有实现或声称 20 邻域搜索。
- **r357 判别实验**：stride=1 纯 LiDAR 收敛到 1778 个 LiDAR 残差，Leica independent/shared RMSE **5.821/5.840 cm**，相对 initial 5.595 cm 仍略差；`lidar_offset_s=-0.1` LVI 的 initial 为 5.474 cm、optimized independent/shared 为 **8.564/11.787 cm**。两者均不采用。
- **固定位姿 r359**：禁止位姿变化、只优化视觉地标时，cost **3158.27→3114.37**，holdout **8.1812→8.1438 px**，地图最大变化仅 3.6e-12 m；联合优化的大幅 cost/像素下降主要来自位姿移动，而非已证实的地标/轨迹精度改善。
- **r360–r362 冻结三窗口与重复**：80–88 s initial/optimized independent RMSE **6.215→7.467 cm**、shared **7.854 cm**；100–108 s **4.183→6.380 cm**、shared **7.998 cm**；60–68 s 重复与 r350 的像素、轨迹和 Leica 数值逐值一致。三窗口 independent RMSE 全部变差，`all_windows_independent_rmse_worse=true`。每次 1,310,720 点、source exact、coverage=1.0。重复性仅指数值确定，不代表精度。
- **IMU r363**：8 个关键帧区间预积分均 `ok`、产生 8 个 IMU 残差，但 solver 未收敛，cost **2.8466e6→1.7125e6**，Leica optimized independent/shared RMSE **80.18/94.73 m**。原始 IMU 在该窗 3112 样本，az 均值 −9.660 m/s²、acc norm 9.674 m/s²，排除简单 ×1000 单位错误。该 run 标记禁止采用；速度/零偏初始化、预积分线性化、噪声权重和 gauge 仍需单独排查。80 m 是失败优化结果，不是数据集精度 benchmark。
- **PCD 补审 r364**：r348、r357 两臂、r359、r363 均已做全量 initial/optimized source/finite/coverage 审计；r359 optimized 与 initial 坐标一致符合固定位姿语义，r363 虽严重退化但仍保留全部 source 行，没有用后处理删点掩盖失败。
- **r340 最终全量审计**：29,400,720/29,400,720 finite，source order/ID/timestamp 逐行 exact；XYZ 位移 mean **13.421 mm**、median **11.590 mm**、P95 **29.219 mm**、P99 **42.726 mm**、max **310.808 mm**，>0.1 m 共 5,568 点、>0.5 m 为 0。轨迹覆盖 **100%**：29,380,665 interpolated、27 exact、20,028 bounded endpoint extrapolated，before-start/gap/nonfinite 均 0。报告 `r346_full_row_audit.json`，审计未删点、未采样、未替换交付 PCD。
- **r358 资产/归档**：新证据 SHA-256 与非破坏性体积清单已写入 `retail/evaluation/r358_*`；未删除、移动或归档任何旧实验。关键交付组约 5.736 GiB，负结果/回归证据组约 0.728 GiB；删除大 PCD/PNG 前必须保留报告并逐路径获得用户授权。

## r365–r366：在线 metric-depth 接线闭环与最终证据复核

- **接线缺口确认**：r317/r319 的深度先验由临时 Python 脚本直接写入冻结快照，历史“种子快照重放”结果有效；但正式 bag 入口的 `--metric-depth-prior` 只打开 Ceres 开关，`attachVisualObservations()` 未填写先验，在线新地标会得到 0 个深度因子。不得把历史种子实验当成在线功能已验证。
- **正式实现**：新增 `frontend/metric_depth_prior.{hpp,cpp}`。仅枚举有至少两条训练观测的有效地标；使用本次完整源扫描、初始逐点轨迹、`T_il/T_ic` 投影到训练关键帧；像素半径 3 px、最多 16 近邻、至少 3 点、0.10 m + 4% 深度聚类、双视图世界坐标 0.30 m + 5% 一致性、`sigma=max(0.5 m,5% depth)`。**holdout 不参与，地标 `p_w` 不移动**；重放先清除旧关联，避免混用。像素空间哈希只加速查询，不是体素化、空间去重或 PCD 输出过滤。
- **可审计性**：每次 fresh bag 写出 `evaluation/metric_depth_association.json`，包含源点数/range/轨迹拒绝、投影点×KF 数、候选/支持/拒绝计数、每个接受地标的参考 KF、深度、sigma、各视图 support、初始/共识坐标和位移；`optimization_summary.json` 与 `ablation_summary.json` 增加 `metric_depth_residuals`。请求深度模式但实际为 0 因子时写明确警告。冻结重放只读快照已有先验，不重新访问 bag。在线关联沿用 `reconstruction.min_range_m/max_range_m` 作为有效源点范围（它只控制哪些点可进入深度索引，不从 PCD 删除任何点）；r365 配置为 0–1000 m，range 拒绝为 0。模块自身默认值为 0.8–100 m，单元测试直接使用默认值。
- **测试与构建**：新增 `test_metric_depth_prior` 4 项（双视图接受且不移动地标、世界不一致拒绝并清旧先验、holdout-only 不生成、range/轨迹失败计数）及优化器非零因子测试。最终 Release + `BUILD_TESTING=ON` **13/13 CTest 通过**，GetDiagnostics 0。
- **r365 NTU 受控结果**：`r365_eee03_60_68_depth_online` 使用与 r350 相同 bag/初值/窗口/9 KF/80 scans/20 次上限；608 个候选地标、1585 条训练观测，1233 条获深度支持，接受 **385 个地标/385 个实际 Ceres 深度因子**；拒绝 154 个少于两视图、98 个低支持、254 个无近邻、69 个多视图不一致。solver 未收敛，cost **4796.6376→1438.3823**。
- **精度仍不采用**：同一 2971 个 holdout 观测、同一 1585 个训练观测键与 r350 完全匹配；holdout RMSE **4.3973→4.5303 px**，训练优化 RMSE **0.7254→0.8530 px**。Leica 72 对 independent RMSE **9.0675→11.2367 cm**（相对 initial 5.5951 cm 均恶化）；shared-initial **13.3324→12.6475 cm**，仅 shared 口径略降且不能抵消 independent 退化。没有据此扫权重、邻域或阈值，不回写外参，不采用轨迹。
- **r365 PCD**：initial/optimized 各 **1,310,720 点**，全 finite、source order/ID/timestamp exact、轨迹覆盖 100%；未因深度拒绝而删点。汇总 `ntu/evaluation/r365_depth_online_controlled_summary.json`，独立 Leica 原始报告 `r365_depth_online_prism.json`。
- **r366 资产复核**：`retail/evaluation/r366_final_evidence_sha256.json` 记录 15 项最终证据；r164/r271/r272 哈希与 r338 完全一致。`r366_non_destructive_inventory.json` 仅统计 r359–r365 新增 NTU run，约 **415.78 MiB**；未删除、移动或归档实验，未提交 git，未重跑全段着色。

## r367–r370：第二序列 NTU、RTK 控制点与跨数据集汇总

- **r367 eee_01 同次初值**：使用独立 ROS domain 重放完整 eee_01 bag，Super-LIO 输出 **3620** 个 IMU-origin TUM 位姿，路径约 262.38 m、四元数有效，覆盖至相对包首 398.67 s；没有使用 GT 构造初值。原始 TUM 存在少量阻塞帧导致的时间乱序，另有最大 1.025 s 全局间隔。E 的轨迹读取会稳定排序，另存 `ntu_eee01_superlio_r367_sorted.tum`（原文件保留并记录 SHA-256）。局部 55–73 s 最大间隔 0.722 s，而 r369 实际导出点的最大轨迹括号间隔仅 **0.1745 s**；旧 `r367_eee01_trajectory_audit.json` 的全局 `usable_for_window=false` 已注明不能代替局部/实际点审计，详见 `r370_eee01_local_coverage.json`。
- **r369 eee_01 60–68 s LVI**：使用与 eee_03 相同的 NTU 标定和 E 配置、9 KF、8 s 窗口、20 次迭代上限；求解 15 次迭代正常收敛，cost **4997.8552→2348.4302**，2649 LiDAR + 2058 visual residual。Leica 严格关联 **68 对**：initial independent RMSE **5.5989 cm**，optimized independent **6.3942 cm**（+0.7953 cm），shared initial **7.5386 cm**；`gate_passed=false`。共同 holdout 有效 3785 条，RMSE **3.4307→3.4861 px**，训练 **2.2637→1.5156 px**；另有 **263 次 holdout 位姿查询失败**，不得把该指标称为全部 holdout 完整覆盖。PCD **1,212,576** 点全 finite、source exact、轨迹覆盖 100%。
- **r368 RTK construction_seq2**：确认 `/livox/points` PointCloud2 可按 `offset_time` 解码；前 10 帧每帧 20,256 点，唯一 input issue 是未支持的 `/camera/image_raw/compressed`。使用官方 `T_il=[-0.011,-0.023,+0.044]`（`p_imu=R_il p_l+t_il`）和同次 `super_lio_seq2_imu.txt`，只运行 **150–195 s LiDAR-only**、9 KF、441 scans。求解收敛，cost **359.8249→340.1794**，39,373 LiDAR residual、0 visual；initial/optimized PCD 各 **8,932,896** 点，source exact、覆盖 100%、最大插值间隔 0.25 s。未启用 IMU/视觉，不把该结果外推到压缩图像 LVI。
- **RTK 评价器**：新增 `scripts/evaluate_rtk_control_points.py` 与 `tests/test_rtk_control_points.py`。沿用官方最近位姿 ≤2 s、IMU→base 杆臂 `[-0.073,-0.023,-0.172]`、ENU→UTM/geoid 规则，不做 SE3/Sim3、尺度或时间偏移拟合。世界→ENU 固定变换只从同次 Super-LIO 与既有官方 ENU 的**前 20 s**恢复（197 个位姿），全段恢复 P99 约 **3.4 µm**；评价器稳定排序时间并拒绝重复时间。Super-LIO 全 16 点回归 RMSE **0.347334 m**，与官方历史约 0.349 m 一致。
- **r368 控制点结果**：16 个离散点均匹配，但 **14 个在优化窗口外，估计坐标变化为 0**；只有 MS0011/MS0010 受影响。两点 initial/optimized RMSE **0.448019→0.448579 m**，平均误差增量 **+0.555 mm**；MS0010 +0.474 mm、MS0011 +0.636 mm，无改善点。全 16 点 RMSE **0.347334→0.347424 m** 不能被解读为“16 点验证 BA 有效”。这些点不是 dense ATE，也未用于拟合。
- **r370 汇总与测试**：`ntu/evaluation/r370_cross_dataset_summary.json` 汇集 eee_03 三窗口、eee_01 和 r365 深度实验；所有 tested NTU independent Leica RMSE 均恶化，所有 PCD source exact + 100% coverage。RTK 单列受影响两点。最终 Release CTest **14/14 通过**（新增 RTK 评价器 3 项合成测试），GetDiagnostics 0；不采用这些轨迹修正、不回写外参、不扫参。

## r371–r374：AC-2 全量确定性、AC-13 provenance、协方差与 validity

- **r371 范围纠错**：首次 audit 使用 CLI 默认 `--duration 20`，只有 15 scans；显式 `--max-scans 0` 后为 200 scans/20 s。两者各自两次核心文件逐字节一致，但都不是全 bag，报告分别保留为 `r371_full_bag_determinism.json`（15 帧，文件名不代表范围）和 `r371_bright_20s_determinism.json`，并在最新状态中明确其限制。
- **AC-2 全量通过**：使用 `--duration 0 --max-scans 0` 对 Bright 完整 bag 独立读取两次，**667/667 scans**。`data_manifest.json` 451,210,913 B、SHA-256 `a2e9ddab241d1dc927bf98713716d2bc496e6fef3e119f87a81fbe38891b6466`；sensor statistics、timestamp audit、frame association 也全部 byte-identical。报告 `bright/evaluation/r371_bright_all_determinism.json`。这证明确定性读取，不证明时间硬件核验或精度。
- **AC-13 run manifest**：`MappingConfig` 保存 `source_path` 和完整 `command_line`；`makeRunManifest` 新建 `provenance/`，复制实际 mapping config、calibration、可选 extrinsic/intrinsics 与命令输入（TUM/冻结 JSON/关键帧/holdout 时间/bag metadata），记录 bytes/SHA-256；记录 `/proc/self/exe` SHA-256、Git HEAD/branch 和仅 E+spec 范围的 porcelain。缺失可选文件明确 `copied=false`，不伪造。大 bag/PCD 不复制。新增 `test_run_manifest`，r372 真实 CLI 也验证 True/True/64 hex。
- **FR-7 协方差**：`BaReport.covariance` 对 ≤12 个非固定关键帧位姿用 Ceres DENSE_SVD 请求 6×6 tangent 边际协方差，顺序 `[rotation,translation]`；固定位姿返回 `all_pose_blocks_fixed`，大窗口跳过，秩亏/缺块/非有限明确失败，不填假矩阵。写入 optimization/ablation summary。它只是模型内优化不确定度，不是独立精度。
- **validity**：每个 fresh/frozen 变体独立写 `evaluation/validity.json`，包含 solver、cost、IMU 因子数、协方差状态、深度请求/实际因子/零因子警告、holdout 有效数与查询失败、PCD 合同；固定 `accuracy_acceptance_passed=false` 并说明外部 Leica/RTK/ATE 才能评价精度。r373 合成 smoke 仅验证链路，不作为真实精度证据。
- **r374 最终验证**：Release + BUILD_TESTING=ON **15/15 CTest 通过**、GetDiagnostics 0；未提交 git、未清理其他 agent 修改、未删除旧实验、未重跑全段着色。历史 r350/r365/r368/r369 等 manifest 保持当时内容，不回写新字段；其配置/初值来源由本任务记录和原 run_context/log 佐证。

## r375–r380：LiDAR Huber 单位修复、受控消融与 R3 仍阻塞

- **r375 配置/磁盘说明**：原始 `/imu/imu` 加速度已是 m/s²，历史 yaml 的 `imu_acc_scale: 9.8066` 会使 r363 类型 IMU 优化发散；r376 起使用新 `ntu/reference/ntu_eee03_superlio_imu_r375.yaml`（`imu_acc_scale: 1.0`），历史 yaml 不静默改写。r375 曾遇磁盘满（后清理 pip cache/ros log），未形成有效结论；当前根盘仅约 3.3 GB 可用，新增 run 前需检查磁盘。
- **LiDAR Huber 单位修复**：`optimization.local_bundle_adjuster.cpp` 原先对归一化 LiDAR 残差使用共享 `HuberLoss(huber_lidar_sigma=0.05)`，等价约 1 mm 阈值，严重削弱 LiDAR 因子；改为按观测 `delta = huber_lidar_sigma / (obs.sigma * max(weight,1e-6))` 的 per-observation `HuberLoss`（米制残差单位）；`calibration_refiner.cpp` LiDAR 外参分支同步；`calibration.hpp`/`e_mapping.cpp` run_context 写明单位语义；`tests/test_factors.cpp` 新增 `LidarHuberDeltaUsesMetricResidualUnits`，固定 landmark metric depth 与 LiDAR 冲突断言 z=0.02±1e-4。
- **r376（LVI+IMU，scale=1.0）**：889 LiDAR + 1585 visual + 8 IMU，19 次迭代收敛，cost **3488.1466→505.2504**；训练/留出 **0.7380/4.1277 px**；独立 Leica **5.5951→10.0120 cm**（shared 12.1754 cm），`gate_passed=false`。
- **r377（LVI+IMU，新 Huber）**：9 次迭代，cost **3518.4045→772.7218**，889 LiDAR + 1585 visual + 8 IMU；训练/留出 **0.8405/4.6554 px**；独立 Leica **5.5951→6.3637 cm**（shared 8.7540 cm）；LiDAR 平均点面残差 **0.01897→0.03522 m** 恶化（视觉主导）。PCD 全量行审计 1,310,720 点全部有限、source exact、轨迹覆盖 100%。
- **r377 诊断**：训练残差 RMS 约 2.03 px，逐 KF 存在竖直系统偏置；全局相机时间偏移拟合仅约 +0.07 ms，可忽略；半径/视角/深度分箱无显著畸变主导。初始→优化位姿变化均值约 6.6 cm（z≈-3.3 cm），关键帧旋转均值约 0.72°/最大约 1.3°；初始→优化 Sim(3) 拟合约 0.9914 尺度（约 0.86% 收缩）、旋转约 4.07°、残差 RMS 约 3.48 cm。提示视觉 BA 造成局部尺度/形状收缩，而 LiDAR 约束不足；仅诊断，不作独立真值。
- **r378（LiDAR-only，新 Huber）**：`--no-visual`，5 次迭代收敛，cost **40.3367→37.7344**，889 LiDAR residual、0 visual/IMU；平均点面残差 **0.01897→0.018217 m** 下降；独立 Leica **5.5951→5.7959 cm**（+0.2008 cm，shared 5.8103 cm），`gate_passed=false`。全量 PCD **1,310,720** 点全部有限、source exact、轨迹覆盖 100%。证明局部点面残差下降不保证独立轨迹改善。
- **r379（LiDAR+IMU，新 Huber）**：`--no-visual --imu`，7 次迭代收敛，cost **528.1867→191.7063**，889 LiDAR + 8 IMU 区间全部成功（0 visual）；保存冻结输入 `ntu/frozen/r379_frozen_ba`（3.30 MB）。平均点面残差 **0.01897→0.02261 m** 恶化；独立 Leica **5.5951→6.1299 cm**（+0.5348 cm，shared 6.5914 cm），`gate_passed=false`。PCD 1,310,720 点全有限、source exact、覆盖 100%；`validity.json` 正常写出且 `accuracy_acceptance_passed=false`。
- **有效性与崩溃修复**：原 `writeRunValidity` 在 `--no-visual` 时访问 `reprojection_metrics.json` 中 null/missing 的 `optimized`，导致 r378 在全部输出完成后抛 `json.exception.type_error.305` 并返回非零、缺少 `validity.json`。已加缺失/非对象分支，r379 验证 rc=0 且写出 validity；Release 重建后 **CTest 15/15** 通过。r378 历史目录不回写。
- **结构限制（R3 阻塞核心）**：`buildBaInput` 用初始位姿从全部 scans 构建世界系局部平面地图，并以初始 dense 轨迹计算 `p_i_reference`；当前 LiDAR BA 实质向冻结初值地图配准。r378 的局部残差下降与独立误差恶化一致表明该结构无法纠正初值漂移/形状误差；解除 R3 需重构该约束（如联合/迭代平面优化或独立相对约束）并用独立参考、留出观测与重复实验验证，禁止采用当前修正或事后调参。
- **r380 汇总与资产**：`ntu/evaluation/r380_ntu_huberfix_ablation_summary.json` 汇总 r376–r379；`retail/evaluation/r380_final_evidence_sha256.json` 记录 43 项新证据（0 缺失）并重核 r374 的 r164/r271/r272 等旧交付哈希未变；`retail/evaluation/r380_non_destructive_inventory.json` 记录 r376–r379 新 run/日志/冻结输入共约 **347.9 MB**，未删除/移动任何旧产物；未提交 git、未清理他人修改、未重跑全段着色。**R3 仍 blocked，六阶段精度验收未完成。**

