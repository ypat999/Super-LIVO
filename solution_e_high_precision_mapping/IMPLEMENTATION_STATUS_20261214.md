# 方案 E 建设状态（2026-12-14）

> **已过时/归档（2026-12-18）**：本文件是 2026-12-14 的阶段快照，其中的测试数量、入口与状态仅代表当时，不再更新。方案 E 已于 2026-12-18 标记为 **ABANDONED（放弃并封存）**，最终状态与交接说明见 [`CLOSURE_20261218.md`](CLOSURE_20261218.md)。

本文件记录本轮实际完成与未完成事项，不替代 `README.md` 的长期方案，也不构成“E 已超越 FAST-LIVO2”的结论。

## 可运行入口

```bash
cd /home/ywj/git/Super-LIVO
source /opt/ros/humble/setup.bash
source install/setup.bash
source solution_e_high_precision_mapping/install/setup.bash

ros2 run super_livo_mapping_e e_mapping audit \
  --bag /home/ywj/slam_data/livo_bag/Bright_Screen_Wall \
  --config solution_e_high_precision_mapping/config/e_bright.yaml \
  --max-scans 0 --duration 0 \
  --output /home/ywj/slam_data/output/e_20261214 \
  --dataset bright --run audit_full_r2

ros2 run super_livo_mapping_e e_mapping optimize \
  --bag /home/ywj/slam_data/livo_bag/Bright_Screen_Wall \
  --config solution_e_high_precision_mapping/config/e_bright.yaml \
  --trajectory /home/ywj/slam_data/output/b_text_sharp_20261212/base20_r1/run/pre.sorted_dedup.tum \
  --start 10 --duration 12 --keyframes 6 \
  --output /home/ywj/slam_data/output/e_20261214 \
  --dataset bright --run <new_run_id>
```

`--visual` 开启 KLT/重投影，`--imu` 开启 IMU 预积分，`--photometric` 显式开启 Patch 实验；`--no-lidar` 可做视觉隔离诊断。几何真实实验默认不解码全部图像。

## 已验证

- Release 构建成功，28 个 gtest 全部通过；Python 工具通过 `py_compile`。
- Bright 全量 Bag 审计：667 LiDAR、13515 IMU、668 Camera，和 metadata 一致；保留 2 次 IMU 轻微乱序、10 帧点时间局部回退及曝光未知标记。
- SE3、轨迹、IMU、点面/重投影投影、外参组合、PCD 写读、PGO 与合成恢复测试。
- 正确读取 Bright 嵌套 `laserMapping.ros__parameters.extrin_calib`，`T_il=[0.04165,0.02326,-0.0284]`，`T_ic` 由 `Rcl/Pcl` 与 `T_il` 推导。
- 真实 12 s 窗口 `geom12_fixed_r9`：6 个关键帧、547659 个点面残差，Ceres 收敛，cost 4754.89→4426.68。该数值是训练参考几何残差，不是独立精度或 ATE。
- `visualonly12_r7`（外参修复前）曾记录 208 个训练观测 RMSE 1.165→0.586 px；仅 1 个留出观测，不能作为泛化或独立改善证据。后续需用修复后的外参重新生成视觉结果。
- `color12_fixed_r9`：2060152 个原始来源点重新生成，1743434 个点获得颜色；PCD 通过自校验和 PCL 解析，默认 `rgb_voxel_size=0`、无体素降采样/空间去重。

## 尚未达到方案验收门槛

1. 真实视觉轨道数量和留出关键帧不足；不能宣称多帧视觉 BA 已带来独立收益。
2. 光度 Patch 已接入并有数学实现，但真实 Bright 的曝光/遮挡/平面 warp 与留出评价尚未完成 E06 验证。
3. 标定精化目前是受控闸门：默认全固定，组合模式拒绝，尚未完成 E07 数值精化与可观测性验收。
4. 回环/PGO 只有合成测试和接口，尚未在真实长序列验证；全局 BA、子地图重建和完整回环检索未完成。
5. 多视角颜色已有评分和投影，但尚未实现真正的逐点深度缓冲遮挡、完整清晰度/曝光模型；Surfel/TSDF/网格未作为正式成果交付。
6. RTK、NTU 和新增自采场景缺少输入；Retail 尚未完成同等窗口验证；未进行多数据集三轮重复实验。
7. Livox `header+offset_time` 与 `timebase` 的时钟语义在该 Bag 上仍需用原始消息和轨迹进一步核对。当前审计同时保存 raw header/timebase，未声称已完成硬件级时间标定。
8. 关键帧之间的优化修正通过插值作用于 dense 初值轨迹；校正区间外保留初值，长缺口/覆盖边界仍需更严格的连续性和协方差传播。

## 结果索引

- 全量审计：`/home/ywj/slam_data/output/e_20261214/bright/e00_data_audit/audit_full_r1/`
- 有效外参后的几何 run：`/home/ywj/slam_data/output/e_20261214/bright/e04_geometry_ba/geom12_fixed_r9/`
- 有效外参后的彩色 PCD：`/home/ywj/slam_data/output/e_20261214/bright/e09_reconstruction/color12_fixed_r9/maps/colored_map.pcd`
- 合成端到端：`/home/ywj/slam_data/output/e_20261214/synthetic/e02_pose_recovery/e2e_r1/`

`geom12_r4`、`color12_r1` 以及修复前使用单位 `T_il` 的真实结果只保留为无效诊断，不得用于性能对比。
