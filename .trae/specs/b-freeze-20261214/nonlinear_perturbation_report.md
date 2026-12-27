# B-04 固定观测集非线性扰动恢复（2026-12-14）

## 数据与基线

- 来源：`b_freeze_20261214/b_freeze_full_r8/factor_observations.csv` 前 **6 个成功因子**，以及同 run `factor_information_debug.csv`。
- r8 整体为 `INCOMPLETE`（VIO 覆盖不足；额外 `imu_propagate` 流因 `uav.imu_rate_odom=false` 为 0），但这不影响将这 6 个已保存因子用于**离线固定观测测试**；不得把 r8 当作完整精度/PCD 轮。
- 每因子保存全部原始观测、世界点、像素、variance/obs weight/quality、IMU 外参、图像位姿和 `T_image_from_host`。
- 基线 used：6/6 与在线 `first_used` 一致；映射到 host 后 H 相对 Frobenius 差约 `8.63e-7–4.93e-5`，b 相对差约 `0.0688%–0.5400%`。详见 `baseline_consistency.json`。
- 合成自检通过：解析/数值 Jacobian 最大绝对误差 `4.04e-8`，无扰动 b 范数 0，已知 0.01 rad（约 0.573°）旋转和独立 3 cm 平移自检可收敛回合成真值。

## 测试矩阵

- 轴：rx/ry/rz、tx/ty/tz。
- 幅值：0.1/0.3/0.5/1.0°；1/3/5/10 cm。
- 每帧×每轴×每档均执行，共 **144 个扰动条件/模式**；两种模式合计 **288 行**。
- `visual_only`：无先验，固定观测与权重，迭代重投影。
- `host_P_sensitivity`：使用记录的当前 host P 和以**扰动后 T0 为中心**的先验，迭代项为 `(P^-1+H)dx=b-P^-1 e_prior`。它不是图像时刻历史协方差更新，也不包含后续 IMU/LIO 重放。
- 不重新跟踪、不更新三维锚点、不重新进行特征关联；超过 60 px 的观测按在线同类门限拒绝，其余权重在每次迭代按当前残差重算 Huber（与在线 recompute 路径近似；源 obs.weight 保留）。
- 求解上限 20 次，所有 iteration limit、非有限/过大步和有效点不足均保留在 CSV。

## 结果（必须连同失败率阅读）

- `visual_only`：144 条中 **135 收敛**，9 条达到迭代上限。
- `host_P_sensitivity`：144 条中 **48 收敛**，96 条达到迭代上限。
- 恢复率以“最终 host 位姿与原记录 host 位姿之差”相对人为扰动计算；**原记录位姿不是真值**。因此：
  - 负恢复率表示最终位姿相对记录参考沿扰动方向更远，不等于优化器发散或真实误差增大；
  - 收敛到另一重投影极小、像素残差下降，也不能解释为相对 GT 的精度改善；
  - 仅报告收敛子集的恢复率会产生选择偏差，故 `recovery_summary.json` 同时给出全部条件、失败原因和“失败按未恢复”的中位数。
- 结果文件：`perturbation_host_v2/nonlinear_perturbation.csv`、`recovery_summary.json`。早期 `perturbation_visual/` 和 `perturbation_host/`（先验中心误设为未扰动参考）**不是最终有效结果**，不得引用；`perturbation_host_v2` 才是修正后的 host-P 口径。

## 解释边界

该测试回答的是：**当前 2D–3D 几何观测在固定对应和权重下，对初始位姿扰动是否具有局部收敛/恢复能力。**

它不回答：真实图像重新跟踪后能否恢复、三维锚点是否正确、历史状态更新是否更好、ATE 是否提高、是否超过 native FL2。当前 6 个代表帧也不足以覆盖全部纹理、深度、视差和退化条件。

后续若扩展，应增加按 H 特征方向/深度/网格覆盖分层的代表帧，并保存每次迭代的位姿、残差和有效点数；不得只挑选收敛帧或成功轴。
