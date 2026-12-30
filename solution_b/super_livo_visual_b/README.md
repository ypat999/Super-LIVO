# super_livo_visual_b（方案 B：ESKF 优先的紧耦合视觉更新）

B 方案是在 Super-LIO 主干的**同一误差状态卡尔曼滤波（ESKF）**内引入视觉观测的紧耦合视觉辅助定位方案。它不做独立 VIO、不维护第二套位姿估计器，视觉只产生带时间语义与协方差的观测残差/雅可比，更新 Super-LIO 的 18 维误差状态，并由主干继续拥有唯一米制地图与主导航状态。

与 A 方案（轻量、可插拔、只做增量注入）不同，B 方案强调**双通道观测 + 多层安全门控 + 可回滚更新 + 退化感知信任域 + 旋转修正支路 + 因果在线着色**，目标是弱几何/弱纹理场景下位姿鲁棒、同时保证视觉误更新可被检测和回滚。

---

## 1. 核心能力

| 模块 | 说明 | 主要代码 |
|---|---|---|
| 事件驱动视觉前端 | 金字塔 LK / pose-guided LK（失败回退标准 LK）、LSSD patch 验证、RGB 联合角点检测（颜色结构张量，抑制纯直边误检） | `include/super_livo_visual_b/image_frontend.hpp` |
| 持久 2D-3D 锚点 | 世界系固定 3D 点 + 参考 patch；失配状态机（弱接受并放大方差 → 连续失配隔离 → holdout 恢复）；帧级全局失配保护；`map_epoch` 管理 | `include/super_livo_visual_b/persistent_anchor_store.hpp` |
| 体素 Patch 特征地图 | 按体素键存储世界点与固定参考 patch，投影后局部 ZNCC 匹配得到亚像素 2D-3D 对应，可选光度 GN 精修；不依赖跨帧 KLT ID、不重做深度关联 | `include/super_livo_visual_b/voxel_patch_map.hpp` |
| 直接光度 Patch 观测 | 观测模型 `ref = gain·I + bias`，gain/bias 在线最小二乘拟合后**冻结**（不进状态）；对 patch 像素行做**秩感知白化压缩**为 ≤6 维等价观测块；像素相关方差膨胀；源帧留出集（modulo split）用于无泄漏评估 | `include/super_livo_visual_b/photometric.hpp` |
| 双通道 ESKF 更新 | 几何重投影观测 + 直接光度观测统一进入 18 维 ESKF；观测级/联合 NIS、秩检查、最小观测数、patch 预算；**非增代价约束**，代价不降或位姿变化超限即回滚；shadow 影子模式 | `include/super_livo_visual_b/visual_update.hpp` |
| 退化感知提交闸门 | 消费 LiDAR 6×6 位姿信息矩阵的特征值/条件数生成退化签名；健康时收紧视觉位姿修正上限、退化时放宽（两档信任域）；无 LiDAR 信息按退化处理 | `include/super_livo_visual_b/runtime/visual_commit_policy.hpp` |
| 相对运动约束 | 固定图像/源位姿与 host 位姿间的相对运动，随宿主修正在迭代中同步变换，不修改历史状态、不重传播 | `include/super_livo_visual_b/types.hpp` |
| 旋转修正支路 | 深度辅助相对旋转（已知帧间平移，联立求解旋转与平面逆深度）；因果滑窗旋转因子图（视觉因子 + 锚定 LIO 一阶先验 + 二阶差分平滑 + clip/slew 信任域），世界系左乘修正 | `rotation_estimator.hpp`、`rotation_refiner.hpp` |
| 在线多视角着色 | 每点最多 K 个视角按相机中心距离 Top-K、中值融合 RGB、纯因果（仅使用已到达历史图像）；有界世界系光度/颜色地图；曝光时刻位姿缓冲 | `online_view_fusion.hpp`、`colored_map_store.hpp`、`runtime/exposure_pose_buffer.hpp` |
| 运行时队列与提交策略 | 有界队列、图像/相机工作线程、提交策略与审计 | `runtime/`、`visual_b_app.cpp` |

---

## 2. 目录结构

```text
super_livo_visual_b/
├── CMakeLists.txt
├── package.xml
├── config/
│   ├── default.yaml                 # 通用正确基线（Bright_Screen_Wall 合并配置）
│   └── visual_lite_ntu_eee03.yaml   # NTU EEE03 公开序列参数
├── launch/
│   └── run_b.launch.py              # 单体可执行 visual_b_app 启动脚本
├── include/super_livo_visual_b/
│   ├── image_frontend.hpp           # 图像前端
│   ├── persistent_anchor_store.hpp  # 持久锚点与失配状态机
│   ├── voxel_patch_map.hpp          # 体素 patch 特征地图
│   ├── photometric.hpp              # 光度残差 / 曝光模型 / 秩感知白化
│   ├── visual_update.hpp            # ESKF 视觉更新与安全门控
│   ├── rotation_estimator.hpp       # 深度辅助相对旋转
│   ├── rotation_refiner.hpp         # 滑窗旋转因子图修正
│   ├── voxel_pose_refiner.hpp       # 体素 patch 位姿精修
│   ├── online_view_fusion.hpp       # 在线多视角颜色融合
│   ├── colored_map_store.hpp        # 有界世界系光度地图
│   ├── color_sampling.hpp / projection.hpp / patch_map_builder.hpp
│   ├── visual_diagnostics.hpp
│   ├── types.hpp
│   └── runtime/                     # 有界队列、曝光位姿缓冲、提交策略、着色 worker
├── src/
│   ├── app/visual_b_app.cpp         # 单体应用：主干 + 视觉支路 + 诊断/输出
│   ├── visual_update.cpp
│   ├── rotation_estimator.cpp
│   ├── rotation_refiner.cpp
│   ├── voxel_patch_map.cpp
│   └── voxel_pose_refiner.cpp
├── tests/                           # 16 项 CTest（投影、ESKF 更新、光度、锚点、旋转、着色等）
└── tools/
    └── export_rgb255_view.py        # RGB 视图导出工具
```

---

## 3. 构建

依赖：ROS 2、Eigen3、OpenMP、OpenCV（core/imgproc/video/calib3d）、PCL（kdtree）、`super_lio`（Super-LIO）、`livox_ros_driver2`、`rosbag2_cpp`。

```bash
# 在工作空间根目录
colcon build --packages-select super_livo_visual_b \
  --cmake-args -DB_LITE_SUPER_LIO_LIBRARY=/path/to/liblio.so
```

> `B_LITE_SUPER_LIO_LIBRARY` 用于显式指定由 B-Lite 对应 Super-LIO 源码树重建的 `liblio.so`（包含 ESKF 回滚重载）；不指定时使用工作空间已安装的 `super_lio::lio`。

## 4. 运行

```bash
source install/setup.bash

# 使用默认启动（默认参数文件 visual_lite_ntu_eee03.yaml）
ros2 launch super_livo_visual_b run_b.launch.py \
  params_file:=/path/to/your_config.yaml

# 或直接运行单体节点
ros2 run super_livo_visual_b visual_b_app --ros-args \
  --params-file solution_b/super_livo_visual_b/config/default.yaml
```

`default.yaml` 是 Bright_Screen_Wall 的合并基线（Super-LIO 主干 + 相机 + 方案 B 视觉参数），运行时建议覆盖 `visual_lite.output_dir` 到新的实验目录。

### 主要输入

- 激光/IMU：`lio.ros.lidar_topic`、`lio.ros.imu_topic`（默认 `/livox/lidar`、`/livox/imu`）
- 图像：`visual_lite.image_topic`（默认 `/left_camera/image`）
- 离线回放：`visual_lite.offline_bag`、`visual_lite.offline_duration_s`、`visual_lite.offline_drain_each_lidar`
- 相机内参/外参：`visual_lite.fx/fy/cx/cy/width/height`、`visual_lite.Rcl/Pcl`、`visual_lite.img_time_offset`

### 输出

所有结果写入 `visual_lite.output_dir`，包括：

- 彩色/未着色点云 PCD 与 `body_scans.csv`（若开启 body 输出）
- `runtime_frames.csv`、`frame_runtime.csv`、`frontend_queue.csv`
- `information_frames.csv`、`information_modalities.csv`（信息矩阵/退化签名审计）
- `photometric_holdout_frames.csv`、`photometric_sample_audit.csv`（光度留出集与样本审计）
- `track_observations.csv`、`propagation_states.csv`

## 5. 测试

```bash
colcon test --packages-select super_livo_visual_b --event-handlers console_direct+
colcon test-result --verbose
```

CTest 覆盖：投影、前端队列、ESKF 更新与扰动恢复、光度模型、颜色采样、有界颜色地图、信息模态、映射坐标契约、持久锚点状态机、旋转细化、在线视角融合、运行时管线、RGB 视图导出。

## 6. 设计约束与文档

- 状态列序遵循 Super-LIO ESKF（旋转 0-2、位置 3-5、速度 6-8、bg 9-11、ba 12-14、重力 15-17），投影雅可比使用 body 右乘旋转误差 + 世界系位置加法。
- 视觉严格不建立独立 VIO/滑窗/MSCKF、不修改历史地图几何；退化检测只消费主干签名。
- 详细设计与冻结报告见：
  - `docs/documents/b_lite_design_plan.md`
  - `.trae/specs/b-freeze-20261214/freeze_technical_report.md`
- 专利规划见 `docs/documents/b_patent_plan.md`。
