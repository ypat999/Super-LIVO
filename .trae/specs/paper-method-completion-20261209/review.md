# Paper Ports 完成度审查与验证记录

日期：2026-12-10  
范围：仅 `third_party/paper_ports/fl2`、`third_party/paper_ports/superlio` 及本规格目录。

## 结论摘要

不能宣称 AC-1～AC-10 全部通过。已完成有界 19D+6K 增广协方差原语、IMU clone 生命周期、VIO 双 knot 联合更新、LIO base-only 联合协方差更新、诊断与地图/warp 接线、退出崩溃修复和 Super-LIO 明确缺陷修复。单元测试与真实 Retail 全袋证明主链路可运行且多次干净退出。

关键未完成边界：

1. **AC-3 的完整 LIO 逐点行时间耦合未完成**。当前 LIO 雅可比只有 base 前 6 列；完整 P 的交叉协方差会让 clones 被修正，但没有按 LiDAR 点采集时刻选择 knot，也没有使用原始采集坐标建立该时刻的点面残差。CSV 明确记录 `lidar_clone_coupling=base_only`。
2. **AC-5 未获得确定性逐位回归证明**。默认关闭时不创建增广状态，且代码审查未改变 19D 求解分支；但实时 bag A/B 的输入到达顺序、有效残差数和地图状态不同，不能把轨迹差异归因于或排除于浮点代码变化。
3. **AC-4 缺少完整 VIO patch 循环的合成图像光度雅可比有限差分测试**。已有投影/端点几何有限差分和在线非零双 knot 行证据。
4. **AC-8 的 home3 全袋复跑和发散修复未完成**。DALIO batch 是有轨迹差异的非无损优化；默认 epsilon 下自然 suppression 为 0；没有精度提升结论。
5. 无真值，因此没有也不能给出绝对 ATE 或精度排名。未做 ASan、长时间运行和 PCD 保存验证。

## 已执行验证

### FL2

- 完整构建成功，日志：`/tmp/paper_ports/completion_20261209/final_build_fl2.log`。
- CTest 5/5 通过：`rs_trajectory_math`、`rs_diagnostics_csv`、`rs_augmented_runtime`、`rs_imu_propagation`、`rs_config_presets`。
- `rs_augmented_runtime_test` 覆盖容量、非法/重复 knot、F/Q 交叉块、独立 Kalman gain 参考、非零先验误差、奇异完全相关 clone、负协方差、边缘化、近 π 旋转和端点索引。
- `rs_imu_propagation_test` 覆盖合成恒角速度积分、clone 时间/旋转、prior、零长度 VIO 复用和帧末清理。
- Retail augmented 两次完整自然播放：
  - `/tmp/paper_ports/completion_20261209/full_aug_011353`：`play_rc=0,node_rc=0`；740 帧，725 帧 4 clones，9,169 次累计 VIO 更新，64,551,261 条非零 knot 行，3,507 次 LIO 更新，无求解/非有限/关闭异常。
  - `/tmp/paper_ports/completion_20261209/full_aug_second_012037`：`play_rc=0,node_rc=0`。
- 地图创建/warp：`/tmp/paper_ports/completion_20261209/mapwarp_counter_012738`，11,309 个新地图特征，14,096 次 creation-snapshot reference warp，干净退出。
- 最新逐像素雅可比清理后短袋：`/tmp/paper_ports/completion_20261209/final_postreview_smoke_013610`，`node_rc=0`，无求解错误。

### Super-LIO

- CTest 4/4 通过：`test_dalio_info`、`test_adaptive_voxel`、`test_octvox_fallback`、`test_batch_map_write`。
- `test_batch_map_write` 验证摘要 `processed=5/early_stopped` 时 40/40 点仍进入 legacy/adaptive、`write=false` 不入图和 26 列计时 CSV。
- adaptive root 被独立淘汰而 legacy 粗网格存活时的单点重建缺陷已修复并加回归。
- 未复跑 home3 全袋，未声称修复 z 下陷、速度异常或确定 `[UpdateMap]` 耗时主因。

## 退出问题的证据链

1. 原始 SIGSEGV：gdb/core 指向点云缓冲释放与 PCL/Eigen 分配 ABI 混用；在 `LIVMapper.cpp` 显式实例化 `pcl/filters/impl/voxel_grid.hpp` 后，多次运行未再出现该 139。全局 `EIGEN_MAX_ALIGN_BYTES=16` 实验仍复现 139，已回退，不作为修复。
2. 后续 SIGABRT：栈/core 证据指向 `publish_odometry` 每帧重建 `TransformBroadcaster`，SIGINT 后 context 失效时创建 `/tf` publisher 抛出未捕获 RCLError。broadcaster 改为初始化时创建一次，且发布前检查 `rclcpp::ok()`。
3. 两次短袋 SIGINT 和两次完整 Retail 自然播放均返回 0；这不是 ASan 无错误的证明。

## 静态审查中发现并修复的问题

- 修正 base/clone 旋转 `priorError` 的左右扰动顺序，并增加解析符号测试。
- 修正 VIO 零测量、求解失败和残差拒绝时只恢复 base、未同步恢复 clones/P 的不一致。
- 每个金字塔层重新固定与 incoming P 匹配的 base/clone 先验，避免把 LIO 前传播名义与 LIO 后协方差混用。
- 修正 VIO segment 到增广状态的端点映射并增加单元测试；最终段第二端点明确映射 terminal base，非法 segment 行会被清零。
- 删除 patch 级陈旧 `JdR/Jdt`，改为逐像素图像梯度计算。
- TF broadcaster 不再每帧重建；空点云判断改为先检查指针。

## 独立只读审查发现与处置

独立只读审查实际检查了两目录 diff 和主要实现，返回 4 条高置信问题。处置如下：

1. **CMake 目标顺序（已修复）**：`rs_imu_propagation_test` 原先在 `imu_proc` 定义前引用该目标。已把测试声明移到 `imu_proc`/依赖定义之后，并保留 CTest 的 ROS 运行库环境。
2. **augmented+td 的未初始化/陈旧 Jacobian（已修复）**：审查指出旧代码在 augmented 行路径不重算 `JdR/Jdt`，td 梯度可能读取未初始化值。主流程此前已定位并改为逐像素重算，本次又把 `Jimg/Jdpi/Jdphi/Jdp/JdR/Jdt` 全部显式清零。
3. **LIO 求解失败后的协方差覆盖（已修复）**：失败回退现在将 `rs_joint_lio_active=false`，最终不再用更新前的 `lio_prior_aug_P` 覆盖 legacy 均值对应的 `state_.cov`。该回退不是完整重启所有 legacy 迭代，失败轮的 `vec` 仍按当前迭代点计算，这一点保留为罕见路径的近似。
4. **无效 augmented 配置的时间基准（已修复）**：同步使用验证后的 `rs_pending_config.augmented`，但 VIO 原先按原始请求 `rs_augmented_requested` 选择曝光末端。已改为按生效的 `rs_cfg.augmented`；原始请求只用于诊断 blocked/requested。

以上修复后已重新配置并完整构建，FL2 CTest **5/5 passed**；随后真实短袋 `/tmp/paper_ports/completion_20261209/review_fixes_smoke_015937` 为 117/117 active、553 次 VIO 和 477 次 LIO 累计更新，`node_rc=0`，无求解失败/非有限/关闭异常。审查本身未执行构建或 bag，不能替代这些验证；审查也未排除全部潜在数值/时序问题。

## Scan-wide 聚焦复核（2026-12-10）

本轮另启动一次独立只读复核，范围是扫描前置 knots、VIO exposure-offset 映射、capacity、solve 与 LIO/VIO 回滚。结论：**未发现阻断问题**；未发现可证实的状态列越界、重复/非单调 knot 放行、global→local 映射错误或 P/clones 回滚错配，也未找到足以单独解释长袋 clone 大修正的明确索引/数学错误。审查采信了提供的线上运行摘要，未独立重放 bag。

审查提出的重要项及处置：

1. **augmented 行模型的 TD 梯度恒零（已修复并在线验证）**：`J_row_base` 原先只在 `!augmented_update` 时约化，却仍用于 `g_td` 和曝光 H。现在无论是否联合更新都计算约化 base 雅可比，clone 列继续使用未约化端点块。新增 `vio_td_gradient/vio_td_jac_sq/vio_td_step` 诊断；显式开启 TD 的 `td_aug_smoke_102319` 中，67/68 active 帧 jac^2 非零并产生非零 step。TD 仍默认关闭；梯度很大且常触及步长上限，不能据此声称在线时间标定准确。
2. **首帧传播时间未初始化（已修复）**：`last_prop_end_time/time_last_scan` 改为 NaN 起始，IMU 初始化和首次真实传播建立有效基准，mapper 对无效基准不扩展扫描。`off_after_time_fix_102604` 的 253 个诊断帧均为 0 clones，未见 NaN/非有限或崩溃，`node_rc=0`。
3. **LIO 诊断把累计量写成上一帧量（已修复）**：CSV 的 LIO updates/base/row/nonzero/out-of-window 改为当前 LIO 更新的 EKF 迭代行次；manager 的进程累计量保留。使用这些字段时不得再与历史全袋累计值直接比较。

本轮验证：FL2 CTest **6/6 passed**，Super-LIO CTest **4/4 passed**，YAML 配置测试通过；CSV schema 为 **62 列**并有非零值 round-trip 测试。LIO/VIO 第 2 次 solve 的真实在线故障注入均进入预期回滚路径，节点随后继续运行并干净退出。

**仍不能将 Task 4/AC-3 或整个规格判为通过**：

- 1x、0.5x、0.25x 回放分别只覆盖约 21.5 s、75.4 s、115.3 s 图像时间，未完成 135 s Retail 的逐帧全量处理；这受 115D 更新成本和队列丢弃影响，不能写成“全袋所有帧通过”。
- 0.25x 长 run `scan_wide_quarter_092718` 后段出现最大 `88.006` 的每帧 LIO clone 修正范数和 `0.854382` 的协方差字段变化，虽无 solve failed/non-finite，但其可观测性、退化区段行为和轨迹影响尚未定位。无真值，不能判断精度是否保持或提升。
- 静态审查不能证明长序列 P 始终半正定、真实 IMU/相机时钟覆盖、近 π SLERP 数值稳定或默认 off 的逐位一致性；这些仍需各自的专项验证。
