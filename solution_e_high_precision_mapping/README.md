# Super-LIVO 方案 E：高精度建模级 LIVO
## 项目建设方案、技术架构与实验实施指导

> **状态（2026-12-18）：ABANDONED（已放弃并封存）。** R3 保持 `blocked`，不再继续算法迭代；最终状态、放弃原因、交付物与复现说明见 [`CLOSURE_20261218.md`](CLOSURE_20261218.md)。以下为原建设方案与技术设计，不代表当前推进状态，也不构成精度通过或优于 FAST-LIVO2 的结论。

**版本：** E0.1  
**日期：** 2026-12-14  
**项目目录：** `solution_e_high_precision_mapping/`  
**建议 ROS 2 Package：** `super_livo_mapping_e`  
**项目定位：** High-Precision LiDAR-Visual-Inertial Mapping

---

# 第一部分：项目定位和建设目标

## 1.1 项目目标

方案 E 是 Super-LIVO 的全新高精度建模方案。

它不以实时导航为首要目标，而是利用 LiDAR、IMU、Camera 的原始观测，通过多帧联合优化、光度 BA、几何约束和全局地图优化，尽可能准确地恢复真实场景。

最终目标是：

1. 获得比实时 LIO 更准确的历史轨迹。
2. 获得更高一致性的三维几何地图。
3. 获得比现有 FAST-LIVO2 更准确的图像与三维点云配准。
4. 消除文字、建筑边缘和细小结构的跨帧重影。
5. 支持长序列全局优化和重新建图。
6. 输出高质量彩色点云及必要的表面模型。

**核心研发理念：**

不再将每一帧 LIO/VIO 的位姿视为最终结果，而是把它们作为初始估计。所有原始观测都保留其时间、坐标系和来源，通过联合优化得到最终轨迹，再重新生成地图。

## 1.2 与 A/B/C/D 的关系

| 方案 | 正式定位 | 在 E 中的作用 |
|---|---|---|
| A | Navigation LIVO | 提供实时定位基线和部分轻量视觉算法参考 |
| B | Tight-Coupled LIVO | 提供几何锚点、因子、诊断及紧耦合实验参考 |
| C | Independent VIO | 提供 Ceres、光度优化、IMU 预积分和边缘化技术参考 |
| D | FAST-LIVO2 | 外部算法对照，不修改其原有实现 |
| E | High-Precision Mapping LIVO | 新建的高精度联合优化和重建系统 |

E 不继承 B 的 UnifiedEstimator 作为最终优化架构，也不直接修改 D 的 FAST-LIVO2。

可以复用已经经过验证的公共算法、数据读取、标定和评测工具，但 E 必须具有独立的状态管理和地图生命周期。

## 1.3 非目标

第一阶段不要求：

- RK3588 实时运行。
- 无延迟的实时 odometry。
- 替代 A 承担无人机导航任务。
- 第一版就实现完整回环和全局 BA。
- 一开始就联合优化所有外参和时间偏移。
- 直接生成完整网格和 UV 纹理模型。
- 通过颜色滤波掩盖几何错误。

先建立高质量局部重建能力，再逐步扩展到完整场景。

---

# 第二部分：总体技术架构

## 2.1 建议采用的架构

E 应采用前端估计、局部联合优化、全局优化和最终重建四层架构。

```text
             原始传感器数据
                    │
       ┌────────────┼────────────┐
       │            │            │
     LiDAR         IMU          Camera
       │            │            │
       └────────────┼────────────┘
                    │
             数据和时序管理
                    │
                    ▼
              前端估计层
       ┌────────────┼─────────────┐
       │            │             │
    LIO 初值     视觉跟踪       局部几何地图
       │            │             │
       └────────────┼─────────────┘
                    │
              关键帧管理
                    │
                    ▼
              局部联合优化
       ┌────────────┼─────────────┐
       │            │             │
    IMU 因子     LiDAR 因子     Visual 因子
       │            │             │
       └────────────┼─────────────┘
                    │
             固定滞后 / 局部 BA
                    │
                    ▼
              全局优化层
       ┌────────────┼─────────────┐
       │            │             │
    子地图       回环因子       全局 BA
       │            │             │
       └────────────┼─────────────┘
                    │
                    ▼
              最终轨迹重建
                    │
          ┌─────────┴─────────┐
          │                   │
      几何重新建图         多视角颜色融合
          │                   │
          └─────────┬─────────┘
                    │
                    ▼
           高精度三维重建成果
```

前端可以采用 Super-LIO 作为初始轨迹生成器，也可以采用 FAST-LIVO2 轨迹作为另一个初值对照。

但前端产生的位姿不得被直接当作最终测量真值。

特别注意：如果使用 Super-LIO 输出的轨迹作为初值，又将相同的原始 IMU、LiDAR 测量重新构造成因子，就不能再将该 LIO 结果当作一份相互独立的高置信度测量重复加入优化器。这属于信息重复计算问题。

## 2.2 四层架构的具体职责

### 第一层：数据与前端

负责：

- 原始数据读取。
- 传感器时间统一。
- IMU 预积分和传播。
- LiDAR 初始去畸变。
- 相机图像金字塔。
- 特征跟踪和初始深度。
- 局部几何地图。
- 关键帧选取。

前端优先保证数据关联可靠，不承担最终全局精度任务。

### 第二层：联合优化

这是 E 的核心。

通过因子图或非线性最小二乘，联合优化：

- IMU 状态。
- 关键帧位姿。
- 速度和 IMU Bias。
- LiDAR 几何约束。
- 视觉特征重投影约束。
- 光度 Patch 残差。
- 必要的标定参数。

初期先做固定局部数据集的 Batch Optimization，之后再实现固定滞后滑窗。

### 第三层：全局优化

负责：

- 多子地图之间的相对配准。
- 回环检测。
- 位姿图优化。
- 全局 BA。
- 子地图重新定位和更新。

不能只修改轨迹而不重新计算地图中的世界坐标。

### 第四层：最终重建

以优化后的轨迹重新处理原始观测：

- LiDAR 逐点运动补偿。
- 多扫描几何融合。
- 平面和表面一致性维护。
- 图像重新投影。
- 遮挡判断。
- 多视角颜色融合。
- PCD / 网格模型输出。

这一层不允许使用未经验证的旧世界坐标点云代替重新去畸变结果。

---

# 第三部分：项目目录和代码结构

## 3.1 仓库目录

建议采用：

```text
Super-LIVO/
│
├── solution_a_lightweight/
│
├── solution_b_tight_coupled/
│
├── solution_c_high_precision_vio/
│
├── solution_d_fastlivo2/
│
├── solution_e_high_precision_mapping/
│   │
│   ├── README.md
│   ├── DESIGN.md
│   ├── ROADMAP.md
│   ├── .gitignore
│   │
│   ├── config/
│   │   ├── e_defaults.yaml
│   │   ├── e_bright.yaml
│   │   ├── e_retail.yaml
│   │   ├── e_rtk.yaml
│   │   ├── e_ntu.yaml
│   │   └── calibration/
│   │
│   ├── super_livo_mapping_e/
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   │
│   │   ├── include/super_livo_mapping_e/
│   │   │   │
│   │   │   ├── common/
│   │   │   │   ├── types.hpp
│   │   │   │   ├── se3.hpp
│   │   │   │   ├── timestamp.hpp
│   │   │   │   └── uncertainty.hpp
│   │   │   │
│   │   │   ├── data/
│   │   │   │   ├── raw_scan.hpp
│   │   │   │   ├── imu_packet.hpp
│   │   │   │   ├── camera_frame.hpp
│   │   │   │   ├── sensor_dataset.hpp
│   │   │   │   ├── frame_association.hpp
│   │   │   │   └── data_manifest.hpp
│   │   │   │
│   │   │   ├── calibration/
│   │   │   │   ├── calibration.hpp
│   │   │   │   ├── camera_model.hpp
│   │   │   │   ├── extrinsic.hpp
│   │   │   │   └── temporal_calibration.hpp
│   │   │   │
│   │   │   ├── trajectory/
│   │   │   │   ├── trajectory_state.hpp
│   │   │   │   ├── trajectory_buffer.hpp
│   │   │   │   ├── trajectory_evaluator.hpp
│   │   │   │   ├── continuous_time_trajectory.hpp
│   │   │   │   └── imu_preintegration.hpp
│   │   │   │
│   │   │   ├── frontend/
│   │   │   │   ├── lidar_initializer.hpp
│   │   │   │   ├── visual_tracker.hpp
│   │   │   │   ├── feature_manager.hpp
│   │   │   │   ├── keyframe_selector.hpp
│   │   │   │   └── local_map_builder.hpp
│   │   │   │
│   │   │   ├── map/
│   │   │   │   ├── submap.hpp
│   │   │   │   ├── surfel.hpp
│   │   │   │   ├── plane_landmark.hpp
│   │   │   │   ├── visual_landmark.hpp
│   │   │   │   └── map_observation.hpp
│   │   │   │
│   │   │   ├── factors/
│   │   │   │   ├── imu_factor.hpp
│   │   │   │   ├── lidar_plane_factor.hpp
│   │   │   │   ├── lidar_edge_factor.hpp
│   │   │   │   ├── reprojection_factor.hpp
│   │   │   │   ├── photometric_patch_factor.hpp
│   │   │   │   ├── calibration_factor.hpp
│   │   │   │   └── loop_factor.hpp
│   │   │   │
│   │   │   ├── optimizer/
│   │   │   │   ├── problem_builder.hpp
│   │   │   │   ├── local_bundle_adjuster.hpp
│   │   │   │   ├── fixed_lag_optimizer.hpp
│   │   │   │   ├── marginalization.hpp
│   │   │   │   ├── pose_graph_optimizer.hpp
│   │   │   │   └── optimization_report.hpp
│   │   │   │
│   │   │   ├── reconstruction/
│   │   │   │   ├── optimized_deskew.hpp
│   │   │   │   ├── geometric_fusion.hpp
│   │   │   │   ├── visibility.hpp
│   │   │   │   ├── multi_view_color.hpp
│   │   │   │   ├── surface_reconstruction.hpp
│   │   │   │   └── export.hpp
│   │   │   │
│   │   │   └── evaluation/
│   │   │       ├── trajectory_metrics.hpp
│   │   │       ├── geometry_metrics.hpp
│   │   │       ├── photometric_metrics.hpp
│   │   │       └── completeness_metrics.hpp
│   │   │
│   │   ├── src/
│   │   │   ├── data/
│   │   │   ├── calibration/
│   │   │   ├── trajectory/
│   │   │   ├── frontend/
│   │   │   ├── map/
│   │   │   ├── factors/
│   │   │   ├── optimizer/
│   │   │   ├── reconstruction/
│   │   │   ├── evaluation/
│   │   │   └── app/
│   │   │
│   │   ├── tests/
│   │   │   ├── unit/
│   │   │   ├── synthetic/
│   │   │   ├── integration/
│   │   │   └── regression/
│   │   │
│   │   ├── launch/
│   │   └── scripts/
│   │
│   ├── experiments/
│   │   ├── README.md
│   │   ├── experiment_matrix.yaml
│   │   ├── baseline/
│   │   ├── synthetic/
│   │   ├── local_ba/
│   │   ├── photometric/
│   │   ├── global/
│   │   └── reconstruction/
│   │
│   └── tools/
│       ├── inspect_bag.py
│       ├── inspect_manifest.py
│       ├── compare_trajectory.py
│       ├── compare_pointcloud.py
│       ├── compare_projection.py
│       └── evaluate_experiment.py
│
├── common/
├── pointcloud_colorizer/
├── third_party/
├── experiments/
└── tools/
```

这里分成三个逻辑层：

- 算法包 `super_livo_mapping_e`。
- 项目文档及配置。
- 项目独立的实验管理。

不建议把全部代码写在一个 `visual_pipeline.cpp` 中，也不建议一开始就拆成大量互相依赖的 ROS 包。

第一版采用一个主要算法 Package，内部模块化即可。

## 3.2 核心类的职责

必须明确以下模块之间的界限。

| 类 | 职责 | 不应该承担的职责 |
|---|---|---|
| SensorDataset | 管理原始传感器观测 | 不进行优化 |
| Calibration | 管理内外参及时间偏移 | 不自动篡改标定 |
| TrajectoryEvaluator | 查询任意时刻状态 | 不保存不可追溯的世界点云 |
| LocalMapBuilder | 建立局部几何地图 | 不修改原始扫描 |
| FeatureManager | 管理特征轨迹 | 不决定最终位姿 |
| ProblemBuilder | 组织优化变量及因子 | 不直接修改原始数据 |
| LocalBundleAdjuster | 优化局部窗口 | 不导出最终地图 |
| PoseGraphOptimizer | 优化全局位姿关系 | 不直接融合 RGB |
| OptimizedDeskew | 使用优化轨迹重新去畸变 | 不重新估计轨迹 |
| GeometricFusion | 生成最终几何地图 | 不承担位置估计 |
| MultiViewColor | 多视角颜色融合 | 不修改几何坐标 |

需要保持原始数据、优化状态和最终地图三个层次相互独立。

---

# 第四部分：基础数据与时间语义

这是 E 最重要的基础设施之一。

B 已经暴露了旧扫描复用和图像时刻与 host 时刻混淆的问题。E 不应该继承这些问题。

## 4.1 原始数据不可变原则

所有原始观测必须保留：

- 原始时间戳。
- 原始坐标。
- 原始点序。
- 原始图像。
- 原始 IMU。
- 原始扫描序号。
- 原始传感器时钟域。
- 原始标定版本。

任何去畸变和坐标变换都产生新数据，不覆盖原始观测。

## 4.2 时间戳管理

建立统一的时间模型：

```text
Raw Sensor Timestamp
        │
        ▼
Clock Domain Identification
        │
        ▼
Clock Offset / Drift Correction
        │
        ▼
Unified Sensor Time
        │
        ├── IMU interpolation
        ├── LiDAR point time
        └── Camera exposure midpoint
```

需要区分：

1. LiDAR 帧时间。
2. LiDAR 每个点的实际测量时间。
3. IMU 时间。
4. Camera 帧时间。
5. Camera 曝光中点。
6. 相机时钟与雷达时钟偏移。
7. 处理和消息到达时间。

不能使用 ROS 消息的到达时间代替传感器测量时间。

对 MID360，应完整保留帧内每点时间信息。对于扫描跨度约 100 ms 的情况，不能把整帧点云简单当成同一时刻采集。

相机使用实际曝光中点作为图像测量时间；若曝光时间已知，还应保存曝光持续时间。

## 4.3 ScanPacket 设计

每一个扫描包建议保存：

```cpp
struct RawScan {
    uint64_t scan_id;
    double header_stamp;
    double reference_stamp;

    std::vector<PointXYZI> points;
    std::vector<double> point_times;

    int64_t raw_clock_domain;
    std::string calibration_id;
};
```

这里仅是接口示意，具体类型应根据 MID360 消息和现有点云结构调整。

每个点保留相对扫描时间，或者保留经明确转换的绝对测量时间。

严格禁止：

- 旧扫描用新位姿重新搬到世界系。
- 用当前图像时间代替扫描时间。
- 将旧去畸变点当作新扫描。
- 将图像时刻和 host 时刻直接混为一谈。

## 4.4 连续时间轨迹

这一项建议在架构初期就考虑。

因为 Livox 帧内点云有明显的时间跨度，只优化离散帧首或帧末位姿是不够的。

建议建立 `TrajectoryEvaluator`，支持：

```text
query(t) -> R_wi(t), p_wi(t), v_wi(t)
```

第一版可以使用关键帧状态之间的 IMU 传播和插值，并在两个状态之间利用 IMU 预积分结果恢复连续运动。

后续根据需要引入连续时间 B-spline 或更高阶轨迹表示。

要求：

- 任意点时间都能够查询对应位姿。
- 相机曝光时刻可查询。
- 去畸变和图像投影使用同一时间口径。
- 优化后的轨迹可以替换旧轨迹重新计算点云。

**连续时间轨迹必须成为 E 的基础设施，而不是等地图已经生成后再补运动补偿。**

---

# 第五部分：优化器与因子设计

## 5.1 优化变量

初始局部优化状态建议：

\[
\mathcal X =
\left\{
T_{wi,k},v_k,b_{g,k},b_{a,k},P_j,\Pi_m
\right\}
\]

其中：

- \(T_{wi,k}\)：第 k 个 IMU 状态的位姿。
- \(v_k\)：速度。
- \(b_g,b_a\)：IMU 陀螺和加速度计偏置。
- \(P_j\)：视觉三维地标。
- \(\Pi_m\)：局部平面或几何地标。

相机位姿通过 IMU 相机外参计算：

\[
T_{wc}=T_{wi}T_{ic}
\]

LiDAR 位姿：

\[
T_{wl}=T_{wi}T_{il}
\]

必须统一所有旋转和平移的扰动定义。

建议在公共 `se3.hpp` 中统一实现，并通过数值差分检验所有因子 Jacobian。

第一阶段不开放所有参数。

先固定：

- 相机内参。
- 相机外参。
- LiDAR-IMU 外参。
- 时间偏移。

后续再逐步评估这些参数的在线精化。

## 5.2 因子一：IMU 预积分

提供相邻关键帧之间的运动约束。

目标：

- 约束旋转。
- 约束速度。
- 约束位置。
- 约束偏置。

实现要求：

1. 保存预积分量。
2. 保存预积分协方差。
3. 保存 Bias 线性化点。
4. 支持 Bias 一阶修正。
5. 偏置变化较大时重新积分。
6. 严格处理时间间隔和缺失样本。

C 中已经有 `preintegration.cpp`，可以借鉴数学实现和测试，但不能未经验证直接复用其当前算法状态。

参考：

`solution_c_high_precision_vio/super_livo_visual_c/src/imu/preintegration.cpp`

验收：

通过已知轨迹、合成 IMU 和有限差分测试，确认预积分残差及 Jacobian 正确。

## 5.3 因子二：LiDAR 点到平面约束

建议作为第一版的核心几何因子。

\[
r_{ij}
=
\mathbf n_j^T
(\mathbf p_{wi}-\mathbf q_j)
\]

其中：

- \(\mathbf p_{wi}\)：扫描点经过当前候选轨迹变换后的世界坐标。
- \(\mathbf q_j\)：局部平面参考位置。
- \(\mathbf n_j\)：局部平面法向量。

优化目标：

\[
E_L =
\sum_{ij}
\rho
\left(
\frac{r_{ij}^2}{\sigma_{ij}^2}
\right)
\]

这里 \(\sigma_{ij}\) 必须考虑：

- LiDAR 距离噪声。
- 平面拟合误差。
- 扫描去畸变误差。
- 地图地标的不确定度。

不能简单把所有点面残差视为相同精度。

第一版优先实现：

- 局部平面提取。
- 点到面残差。
- 鲁棒核。
- 观测关联。
- 法向量和协方差质量检查。

第二版再增加直线、边缘和结构约束。

特别注意：构造当前扫描的几何残差时，应避免把当前扫描本身已经贡献的点直接作为独立参考地图，又重复计算相同信息。建议建立历史局部子地图，或者明确采用留一帧的观测关联策略。

## 5.4 因子三：视觉重投影约束

第一版先使用成熟的 2D–3D 几何观测。

\[
r_{ij} =
\mathbf z_{ij}
-
\pi(KT_{cw,i}P_j)
\]

作用：

- 多帧视觉关联。
- 约束历史关键帧。
- 提供与 LiDAR 几何互补的位姿信息。
- 为后续直接光度 BA 提供初始化。

与 B 当前 MSCKF 简化版本不同，E 应允许历史关键帧位姿参与联合优化。

不要将所有历史位姿固定后，仅修正最后一帧。

需要正确管理：

- 特征初始化。
- 深度与不确定度。
- 特征轨迹。
- 关键帧观测关系。
- 重投影协方差。
- 锚点失效。

## 5.5 因子四：直接光度 Patch

这是 E 后续的重要技术壁垒。

当前 B 的 `PhotometricConstraint` 是单点采样式的灰度残差原型，不是完整直接法 Patch。

E 应独立实现：

`DirectPatchFactor`

每个地图地标保留：

- 参考帧 ID。
- 参考图像时间。
- 参考像素位置。
- 参考 Patch。
- 三维位置。
- 局部平面法向量。
- 深度和协方差。
- 曝光参数。
- 遮挡和有效性信息。

### 光度残差

建议采用：

\[
r_{ij}(\mathbf u)
=
I_j(\mathbf u')
-
(a_{ij}I_i(\mathbf u)+b_{ij})
\]

其中：

- \(I_i\)：参考图像。
- \(I_j\)：当前图像。
- \(a_{ij}\)：光度增益。
- \(b_{ij}\)：亮度偏置。
- \(\mathbf u'\)：经过几何 Warp 后的目标像素位置。

多像素 Patch 的总代价：

\[
E_V =
\sum_{i,j,\mathbf u}
\rho\left(
\frac{r_{ij}(\mathbf u)^2}{\sigma_I^2}
\right)
\]

初始建议：

| 参数 | 初始设计 |
|---|---|
| Patch | 8×8 |
| 金字塔 | 4 层 |
| 亚像素采样 | 双线性 |
| 光度模型 | Gain + Bias |
| 几何模型 | 平面辅助仿射 Warp |
| 优化范围 | 多关键帧 |
| 参考帧 | 保留质量较高的历史图像块 |

不能简单扩大 Patch 后直接计算灰度误差。

必须根据三维平面、深度和相机相对运动计算 Patch Warp，处理透视变化。

还要处理：

- 遮挡。
- 深度不连续。
- 图像边界。
- 动态物体。
- 曝光突变。
- 图像模糊。
- 光度变化。

### 实现顺序

先实现固定几何、固定位姿的 Patch 重投影和图像采样测试。

再实现单帧位姿优化。

之后实现多关键帧联合光度 BA。

最后将它与 IMU 和 LiDAR 因子联合优化。

不要第一版就同时优化全部光度、几何和标定参数。

## 5.6 因子五：标定约束

后续支持优化：

\[
\Theta =
\{T_{ic},T_{il},\Delta t_{ic},\Delta t_{il},K,D\}
\]

但必须有明确的先验和可观测性判断。

建议依次开放：

1. 固定所有标定。
2. 单独检查时间偏移敏感性。
3. 单独检查外参敏感性。
4. 在激励充分的数据上尝试小范围精化。
5. 比较精化前后的独立测试结果。

不允许所有参数一开始就自由优化。

否则外参误差、时序误差、轨迹误差可能互相吸收，导致训练数据残差降低，却无法提高真正的重建准确性。

## 5.7 优化目标

完整目标可以表示为：

\[
E(\mathcal X)=
E_{\rm IMU}
+\lambda_L E_{\rm LiDAR}
+\lambda_R E_{\rm Reprojection}
+\lambda_P E_{\rm Photometric}
+\lambda_C E_{\rm Calibration}
\]

权重必须结合各因子的协方差和统计口径设计，不能简单凭经验给每项乘一个相同的权重。

同一原始观测不能通过不同模块重复作为独立测量计入。

---

# 第六部分：优化器选择及实施方式

## 6.1 第一版建议采用 Ceres

理由：

1. 当前 C 方案已经使用 Ceres。
2. 已有滑窗、预积分和边缘化的相关代码。
3. 方便建立自定义 IMU、LiDAR、视觉和光度残差。
4. 适合离线批量优化。
5. 可以先完成小规模局部 BA，不必立即实现实时增量优化。

E 第一版建议统一使用 Ceres，不要一开始同时引入 Ceres 和 GTSAM。

参考代码：

- `solution_c_high_precision_vio/super_livo_visual_c/CMakeLists.txt`
- `super_livo_visual_c/src/backend/sliding_window.cpp`
- `super_livo_visual_c/src/backend/marginalization.cpp`

这些代码可以作为实现参考，但必须重新审查因子定义、变量布局、边缘化和数值稳定性。

后续如果确实需要增量实时优化，再单独评估 GTSAM。

## 6.2 第一阶段不急于实现边缘化

建议先完成：

**小规模完整 Batch Optimization。**

例如选取 10–30 秒的数据段，建立有限数量的关键帧和地标，将整个局部窗口一起优化。

优点：

- 更容易检查真实的联合优化结果。
- 不需要立即处理复杂的边缘化先验。
- 能直接验证历史位姿是否可以被共同修正。
- 更容易定位某个因子的错误。

待 Batch Optimization 通过人工扰动恢复和真实数据验证，再加入固定滞后滑窗。

这里的 10–30 秒是第一轮数据段长度，不意味着所有原始图像都必须成为关键帧。

初始可选 5–15 个关键帧进行小规模试验，之后根据视差、几何覆盖和计算能力扩展。

## 6.3 固定滞后窗口

后续实现：

- 关键帧状态保留。
- 特征观测管理。
- IMU 预积分。
- 旧状态边缘化。
- 先验信息保留。
- 轨迹连续更新。

一定要对边缘化先验进行专门测试。

不能只因为滑窗长度固定，就认为已经正确实现固定滞后平滑。

---

# 第七部分：地图系统设计

## 7.1 两套地图

E 应同时维护两种地图。

### 实时局部地图

用于：

- 前端扫描匹配。
- 初始深度关联。
- 局部几何参考。
- 关键帧选择。

可以复用 OctVox 或现有 Super-LIO 地图。

### 高精度重建地图

用于：

- 多帧联合优化。
- 表面一致性维护。
- 全局地图重建。
- 最终点云融合。

建议第一版采用：

- 局部平面 Landmarks。
- Surfel 或稀疏平面表示。
- 观测来源追踪。
- 协方差估计。

暂时不要求构造完整高分辨率稠密地图。

## 7.2 地图元素设计

每个几何元素至少保存：

| 字段 | 作用 |
|---|---|
| landmark_id | 唯一标识 |
| position | 世界位置或局部地图坐标 |
| normal | 平面法向量 |
| covariance | 几何不确定度 |
| support_scale | 平面或 Surfel 空间范围 |
| observation_count | 观测数量 |
| source_scan_ids | 来源扫描 |
| keyframe_ids | 来源关键帧 |
| last_update | 最近更新时间 |
| map_version | 所属地图版本 |

地图地标的位置不应被视为不可变的真值。

历史状态被优化后，相关的点云和地图地标必须具备重新计算的能力。

## 7.3 地图更新机制

建议使用：

```text
原始扫描
   │
   ▼
原始观测存储
   │
   ▼
当前轨迹评估
   │
   ▼
临时去畸变点云
   │
   ▼
局部几何关联
   │
   ▼
优化后的轨迹
   │
   ▼
重新去畸变
   │
   ▼
最终地图融合
```

不要直接将前端每次输出的世界坐标点云永久写入最终地图。

这是 E 相较于现有实时 LIVO 的关键区别之一。

---

# 第八部分：多视角颜色和最终模型重建

## 8.1 颜色融合应当是独立模块

A 可以继续使用当前 Colorizer 输出实时彩色点云。

E 应建立自己的离线多视角颜色处理流程。

输入：

- 最终优化轨迹。
- 原始图像。
- 原始图像时间。
- 优化后的几何地图。
- 相机标定。
- 表面可见性。

输出：

- 每个几何点或表面的多个有效颜色观测。
- 颜色质量统计。
- 最终 RGB。

## 8.2 颜色质量评价

不能仅靠 RGB 平均或 KNN。

每个图像观测考虑：

1. 遮挡关系。
2. 视角入射角。
3. 投影距离。
4. 图像清晰度。
5. 局部曝光。
6. 表面深度边缘。
7. 位姿不确定度。
8. 纹理内容和局部对比度。

同一个表面被多个视角观察时，先进行颜色质量评价，再选择或鲁棒融合。

不能跨越几何边缘做颜色平滑。

## 8.3 第一版暂不做复杂网格

先输出：

- 原始几何 PCD。
- 优化几何 PCD。
- 最终彩色 PCD。

当几何表面质量和图像纹理已经稳定后，再考虑：

- Surfel 融合。
- TSDF。
- 网格提取。
- UV 纹理映射。

不要把网格重建和核心位姿优化同时作为第一阶段任务。

---

# 第九部分：项目构建与运行环境

## 9.1 基础环境

沿用现有项目环境：

- Ubuntu 22.04。
- ROS 2 Humble。
- C++17。
- Eigen3。
- OpenCV。
- Ceres。
- PCL。
- yaml-cpp。
- rosbag2。

E 第一阶段建议在现有 x86 开发环境上完成优化算法验证。

RK3588 暂时只作为后续性能测试平台，不应限制第一版优化器设计。

## 9.2 主要依赖

建议：

| 依赖 | 用途 | 是否必须 |
|---|---|---|
| Eigen3 | 状态、矩阵、几何 | 必须 |
| OpenCV | 图像金字塔、Patch、投影 | 必须 |
| Ceres | 非线性优化 | 必须 |
| PCL | 点云处理和导出 | 必须 |
| yaml-cpp | 独立配置文件 | 必须 |
| rosbag2_cpp | 原始 Bag 读取 | 必须 |
| ROS 2 Humble | 传感器消息及运行环境 | 必须 |
| GTSAM | 增量因子图 | 暂不引入 |
| Sophus | SE3/SO3 工具 | 可选，优先统一现有 SE3 实现 |
| Open3D | 评测和可视化 | 可选，不作为核心依赖 |

建议首先复用 C 已经具备的 Ceres 依赖，不要重复建立两套优化器基础设施。

## 9.3 package.xml 依赖建议

```xml
<buildtool_depend>ament_cmake</buildtool_depend>

<depend>rclcpp</depend>
<depend>sensor_msgs</depend>
<depend>nav_msgs</depend>
<depend>geometry_msgs</depend>
<depend>cv_bridge</depend>

<depend>rosbag2_cpp</depend>
<depend>rosbag2_storage</depend>

<depend>eigen</depend>
<depend>libopencv-dev</depend>
<depend>libceres-dev</depend>
<depend>libpcl-all-dev</depend>
<depend>libyaml-cpp-dev</depend>

<depend>super_livo_common</depend>

<test_depend>ament_cmake_gtest</test_depend>
```

具体依赖名称应以当前系统 rosdep 和现有 package.xml 的声明方式为准。不要重复引入不需要的 ROS 节点依赖。

第一版 E 的核心算法包不应强制依赖 `super_lio`。Super-LIO 只通过独立的初始化适配层提供初始轨迹。

这样可以使 E 的离线算法完全独立运行，也方便日后换用不同前端。

## 9.4 CMakeLists.txt

参考 C 的模块化构建方式。

初始结构：

```cmake
cmake_minimum_required(VERSION 3.16)
project(super_livo_mapping_e)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)
find_package(yaml-cpp REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

find_package(super_livo_common REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/data/sensor_dataset.cpp
  src/calibration/calibration.cpp
  src/trajectory/imu_preintegration.cpp
  src/trajectory/trajectory_evaluator.cpp
  src/frontend/visual_tracker.cpp
  src/frontend/keyframe_selector.cpp
  src/map/local_map_builder.cpp
  src/factors/imu_factor.cpp
  src/factors/lidar_plane_factor.cpp
  src/factors/reprojection_factor.cpp
  src/optimizer/problem_builder.cpp
  src/optimizer/local_bundle_adjuster.cpp
  src/reconstruction/optimized_deskew.cpp
  src/reconstruction/geometric_fusion.cpp
  src/evaluation/geometry_metrics.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  include
  ${super_livo_common_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  Eigen3::Eigen
  Ceres::ceres
  ${OpenCV_LIBS}
  ${PCL_LIBRARIES}
  yaml-cpp
)

add_executable(e_reconstruct
  src/app/e_reconstruct.cpp
)

target_link_libraries(e_reconstruct
  ${PROJECT_NAME}
)

ament_target_dependencies(e_reconstruct
  rclcpp
  rosbag2_cpp
  rosbag2_storage
  sensor_msgs
  nav_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # 后续按模块逐步加入独立测试
endif()

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  INCLUDES DESTINATION include
)

install(TARGETS e_reconstruct
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_dependencies(
  Eigen3 OpenCV Ceres PCL
  super_livo_common
)

ament_package()
```

这是项目初始构建骨架，后续应随着模块实现调整源文件和依赖。特别是 ROS bag 读取层应与纯算法层解耦，避免优化器内部依赖 ROS 消息类型。

## 9.5 构建步骤

首先安装依赖：

```bash
sudo apt install -y \
  libeigen3-dev \
  libopencv-dev \
  libceres-dev \
  libpcl-dev \
  libyaml-cpp-dev \
  ros-humble-rosbag2 \
  ros-humble-rosbag2-storage-default-plugins \
  ros-humble-cv-bridge
```

进入仓库：

```bash
cd ~/git/Super-LIVO
```

加载环境：

```bash
source /opt/ros/humble/setup.bash
source third_party/Super-LIO/install/setup.bash
```

构建公共模块：

```bash
colcon build \
  --packages-select super_livo_common \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

构建 E：

```bash
colcon build \
  --packages-select super_livo_mapping_e \
  --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON
```

执行测试：

```bash
colcon test \
  --packages-select super_livo_mapping_e \
  --event-handlers console_direct+
```

加载编译结果：

```bash
source install/setup.bash
```

运行：

```bash
ros2 run super_livo_mapping_e e_reconstruct \
  --config solution_e_high_precision_mapping/config/e_bright.yaml \
  --bag /path/to/Bright_Screen_Wall \
  --output /path/to/output/e_bright_test
```

命令行接口仅作为建议，实际 CLI 参数可以在第一版实现时定型。

## 9.6 构建纪律

必须遵循：

1. Release 构建作为正式实验版本。
2. Debug 构建用于 Jacobian、数值和内存诊断。
3. 不盲目启用 `-ffast-math`，避免影响优化器数值稳定性。
4. x86 和 ARM 分别构建，不直接复用不兼容的二进制。
5. 记录编译器版本、CMake 参数、Ceres 版本和依赖版本。
6. 实验必须记录 Git commit 和二进制哈希。
7. Debug、ASAN、UBSAN 版本不得与正式性能结果混用。

---

# 第十部分：实验系统和实验数据

## 10.1 现有数据集分工

建议使用现有数据资源建立 E 的多层实验体系。

| 数据集 | 主要用途 | 重点 |
|---|---|---|
| Bright_Screen_Wall | 视觉精度主测试 | 文字、边缘、重复纹理、光度配准 |
| Retail_Street | 长序列综合测试 | 运动、转向、连续重建 |
| RTK-SLAM Dataset | 绝对几何评价 | 已知位置、尺寸和参考测量 |
| NTU VIRAL eee_03 | 退化对抗 | 走廊、几何信息不足 |
| 自采室内数据 | 可控场景 | 平面、直线、重复扫描 |
| 自采建筑结构数据 | 真实建模测试 | 立面、棱边和多深度结构 |

### Bright_Screen_Wall

作为 E 的首要视觉重建测试集。

保留目前约 66.7 秒的完整数据，重点针对：

- 墙面文字。
- 屏幕线条。
- 细节边缘。
- 横向重影。
- 多帧投影一致性。

现有 r5、r6 可以作为历史算法基线，但不能直接将不同分支的输出作为严格 A/B 对照。

### Retail_Street

用于测试：

- 长序列优化稳定性。
- 快速转动。
- 多关键帧关联。
- 长时间漂移。
- 几何和纹理在运动条件下的统一表现。

需要继续使用公开数据集的正确相机标定和时间偏移，不允许使用其他设备的标定文件。

### RTK-SLAM Dataset

用于绝对精度验证。

现有数据具有全站仪参考测量，标称测量精度小于 1 cm，但其参考点数量和空间覆盖有限。

不能把稀疏参考点误认为稠密三维地面真值。

它适合评价：

- 绝对位置。
- 已知几何尺寸。
- 已知平面和测量位置。
- 不同方法的刚体偏差。

### NTU VIRAL

用于退化环境的辅助实验。

不作为 E 超越 FAST-LIVO2 的唯一依据，重点观察视觉和 LiDAR 互补约束在退化条件下的表现。

## 10.2 新增人工几何测试场景

建议单独搭建一组能够建立独立测量参考的场景：

1. 精密平面。
2. 两个或多个相交平面。
3. 已知间距的平行平面。
4. 已知尺寸的矩形结构。
5. 有明确棱边的建筑模型。
6. 高低不同、深度差明显的目标。
7. 文字和细小纹理目标。

通过标定板、独立测距和全站仪等手段建立参考几何。

这组数据非常重要。

因为真实场景没有稠密 GT 时，单纯比较点云颜色和视觉观感很难证明 E 的几何精度确实更高。

---

# 第十一部分：E 的阶段实验矩阵

建议把实验分成十个阶段。

## E00：数据完整性和时序审计

目的：保证后续优化使用的观测完全正确。

操作：

- 完整读取原始 Bag。
- 统计每个传感器的消息数量。
- 检查时间戳连续性。
- 检查时间域。
- 检查传感器帧率。
- 检查图像曝光信息。
- 检查扫描帧内点时间。
- 核对相机内外参。
- 生成统一时间表。

输出：

```text
data_manifest.json
timestamp_audit.csv
calibration_manifest.yaml
sensor_statistics.json
```

验收：

- 所有观测能够明确追溯来源。
- 所有时间偏移有来源或明确标记为未知。
- 缺失消息有统计。
- 无静默替代时间戳。
- 原始数据可重复读取。

未通过 E00，不允许开展精度优化实验。

## E01：数学模型和因子单元测试

目的：证明优化数学正确。

必须覆盖：

| 测试 | 内容 |
|---|---|
| SE3 | 旋转、平移、扰动和逆变换 |
| IMU | 预积分及 Bias 修正 |
| LiDAR | 点面残差及 Jacobian |
| Reprojection | 投影及位姿 Jacobian |
| Photometric | Patch Warp 和光度 Jacobian |
| Calibration | 外参及时间偏移 Jacobian |
| Marginalization | 边缘化前后信息一致性 |

重要要求：

所有因子 Jacobian 都要进行有限差分验证。

建议使用双精度数值差分，并针对不同尺度、接近零旋转、不同深度和边界情况分别测试。

对于良好条件下的普通数值测试，可把解析 Jacobian 与数值 Jacobian 的相对误差 \(10^{-5}\) 作为初始工程验收目标；病态和边界情况另行制定容差。

## E02：合成数据人工位姿恢复

这是 E 最重要的早期实验之一。

构造一套具有已知真值的模拟场景：

- 已知相机内参。
- 已知外参。
- 已知 IMU 数据。
- 已知扫描点云。
- 已知真实轨迹。
- 已知三维结构。
- 已知图像观测。

人为给初始轨迹添加误差。

建议：

| 项目 | 扰动范围 |
|---|---|
| 平移 | 1、3、5、10 cm |
| 旋转 | 0.1°、0.3°、0.5°、1° |
| 时间偏移 | 1、5、10、20 ms |
| 外参扰动 | 按标定不确定度设置 |
| 特征外点 | 0%、5%、10%、20% |
| 光度变化 | Gain、Bias 和局部遮挡 |

分别验证：

- 视觉几何因子。
- LiDAR 几何因子。
- IMU 因子。
- 组合因子。

观察优化前后的轨迹误差、地图误差和收敛过程。

验收重点：

- 位姿扰动能被恢复。
- 优化残差正确下降。
- 不发生发散。
- Jacobian 数值验证通过。
- 各方向可观测性差异可解释。
- 各个因子单独及组合运行均符合预期。

不能只用最终 cost 下降判断成功。

## E03：固定观测集非线性恢复

目的：把人工真值测试转移到真实图像和真实扫描上。

固定：

- 原始图像。
- 特征观测。
- 三维锚点。
- LiDAR 几何点。
- 时间戳。
- 标定。

对初始位姿人工扰动，重新进行完整投影和优化。

严格禁止优化过程中通过重新选择更有利的特征来改变观测集，除非专门设置为独立实验分支。

输出：

```text
initial_pose.csv
perturbed_pose.csv
optimized_pose.csv
factor_cost.csv
jacobian_stats.csv
convergence_report.json
```

验收：

- 收敛方向与人工扰动相符。
- 收敛范围能够量化。
- 不同方向的恢复能力明确。
- 不同深度和纹理条件下具有可解释的表现。
- 留出观测得到一致改善。

## E04：几何联合优化基线

目的：先不依赖直接法视觉，验证多帧 IMU + LiDAR 优化的收益。

输入：

- Super-LIO 初始轨迹。
- 原始 IMU。
- 原始 LiDAR 扫描。
- 局部平面地图。

实验分组：

| 组别 | 内容 |
|---|---|
| E04-0 | 原始 Super-LIO 轨迹直接建图 |
| E04-1 | IMU + LiDAR 局部联合优化 |
| E04-2 | 增加不同关键帧策略 |
| E04-3 | 增加不同平面和几何约束 |

全部使用同一组原始扫描。

比较：

- 平面残差。
- 点到参考面的距离。
- 重复扫描偏差。
- 建筑边缘和直线错位。
- 轨迹真值误差（有真值时）。

这一步必须先完成。

如果单纯几何联合优化不能产生稳定收益，就不应该急于加入 Direct Photometric BA。

## E05：视觉几何因子消融

在 E04 基础上增加多帧视觉重投影约束。

实验：

| 组别 | 因子 |
|---|---|
| E05-0 | IMU + LiDAR |
| E05-1 | IMU + LiDAR + 视觉重投影 |
| E05-2 | 不同特征数量 |
| E05-3 | 不同关键帧策略 |
| E05-4 | 不同锚点不确定度 |
| E05-5 | 不同视觉观测分布 |

目的：

确定视觉几何约束是否真正提高历史位姿和地图质量。

重点排查：

- 视觉因子是否提供新信息。
- 是否与 LiDAR 信息高度重复。
- 特征深度是否可靠。
- 历史关键帧是否成功参与优化。
- 视觉约束是否在弱纹理或低视差区域错误影响地图。

## E06：Direct Photometric BA

这是 E 的视觉算法核心实验。

在 E05 基础上逐步开放 Patch：

| 组别 | 模型 |
|---|---|
| E06-0 | 不启用光度因子 |
| E06-1 | 单层单 Patch 光度优化 |
| E06-2 | 多尺度 Patch |
| E06-3 | 平面辅助仿射 Warp |
| E06-4 | Gain + Bias |
| E06-5 | 多关键帧联合光度 BA |
| E06-6 | 几何和光度联合优化 |

比较：

- 训练图像光度残差。
- 留出图像光度残差。
- 留出图像重投影误差。
- 位姿恢复误差。
- 墙面文字边缘宽度。
- 多视角纹理重影。

重点防止过拟合。

参与优化的图像残差变小不等于三维模型更加准确。

## E07：时间和外参精化

在 E06 已稳定的基础上，开展时空标定优化实验。

建议按照单变量开展：

- 固定全部外参和时间偏移。
- 只优化 Camera-IMU 时间偏移。
- 只优化 LiDAR-IMU 时间偏移。
- 只优化 Camera-IMU 外参。
- 在运动激励充分的情况下进行组合优化。

每组实验必须记录：

- 参数初值。
- 参数终值。
- 参数变化量。
- Hessian 信息量。
- 参数相关性。
- 留出数据误差。
- 参考标定误差。

不允许仅以训练数据残差下降作为接受标准。

## E08：全局优化和回环

局部 BA 取得稳定收益后再启动。

依次实现：

1. 子地图划分。
2. 回环候选检索。
3. 点云几何配准。
4. 回环协方差评价。
5. 全局位姿图。
6. 全局优化。
7. 必要的局部 BA。
8. 地图重新生成。

回环候选不能只看图像相似度。

必须经过几何验证，避免把重复纹理或相似墙面误判为同一地点。

验收：

- 闭环区域对齐。
- 长距离结构一致。
- 重复经过区域的平面位置一致。
- 不产生明显的局部地图拉伸。
- 优化前后受影响的地图部分能够正确重新生成。

## E09：最终几何与颜色重建

使用最终优化轨迹重新处理全部原始扫描和图像。

分别输出：

1. 最终无色几何点云。
2. 多视角彩色点云。
3. 可选 Surfel 地图。
4. 可选三角网格。
5. 可选纹理模型。

验收：

- 几何精度独立评测。
- 文字边缘重影显著降低。
- 多视角颜色一致。
- 遮挡边界正确。
- 地图不存在无法解释的重复层。
- 导出文件完整。

## E10：全数据集综合对比

最后进行跨数据集验证，确认算法不是只对 Bright_Screen_Wall 有效。

至少选取：

- Bright_Screen_Wall。
- Retail_Street。
- RTK-SLAM。
- NTU VIRAL。
- 一组自采场景。

每组至少进行多次完整重复运行，正式对比建议至少三轮，并报告均值、中位数、标准差和异常轮次。

---

# 第十二部分：和 FAST-LIVO2 的公平对比

## 12.1 D 是固定的官方对照系统

保留现有：

`solution_d_fastlivo2/`

不将其重命名为 E，也不将 E 的代码合并进去。

D 继续维护：

- 官方 FAST-LIVO2 fork。
- 本机相机适配。
- 官方参数。
- 官方算法配置。
- 实际运行和输出目录。

E 的正式对照基线就是这个 D 对应的 FAST-LIVO2。

## 12.2 对照组

建议最终形成：

| 组别 | 算法 |
|---|---|
| SL | 纯 Super-LIO |
| A | Navigation LIVO |
| B | 冻结的 Tight-Coupled LIVO |
| D / FL2 | 官方 FAST-LIVO2 |
| E | High-Precision Mapping LIVO |

初期不需要每组都参加每个实验。

E 早期主要和 SL、FL2 对比，A/B 用于了解不同架构的贡献。

## 12.3 公平性要求

必须使用：

- 相同原始 Bag。
- 相同传感器标定。
- 相同图像时间口径。
- 相同扫描数据范围。
- 相同评价区域。
- 相同几何参考。
- 相同点云比较尺度。
- 相同有效性检查。

轨迹可以按既定评测协议对齐。

地图比较原则上只允许 SE(3) 刚体对齐，不允许利用自由尺度拟合掩盖尺度错误。

特别注意已有 D 的运行环境存在相机时钟和雷达设备时钟差异，需要使用正确的实测偏移。

不同系统必须核对真实使用的时间参数，不能只看配置文件名。

对于 E，允许离线优化。因此不能拿 E 的离线耗时与 FAST-LIVO2 的单帧实时延迟直接判断优劣。应分别报告最终精度和计算成本。

## 12.4 现有评测工具

优先使用仓库已有工具：

- `tools/odom_vs_gt.py`
- `tools/rtk_pcdev.py`
- `tools/traj_compare.py`
- `tools/latency_probe_cpp`

尤其建议扩展 `rtk_pcdev.py` 的点云评价能力，使其适合 E 的高精度模型对比。

现有 L1/L2/L3 三层点云评价可以保留，但 L3 参考面精度不足的问题必须解决，不能直接采用无法区分方法优劣的指标。

---

# 第十三部分：E 的评价指标

不能只看 ATE，也不能只看点云渲染效果。

## 13.1 轨迹质量

有真值时：

- ATE RMSE。
- ATE Median。
- RPE Translation。
- RPE Rotation。
- 绝对位置偏差。
- 轨迹尺度。

无真值时：

- 闭环误差。
- 重复路线一致性。
- 独立视觉留出重投影误差。
- 多次回放稳定性。

## 13.2 几何质量

建议重点建立：

| 指标 | 评价对象 |
|---|---|
| Point-to-Plane RMSE | 局部表面拟合 |
| Point-to-Plane Median | 表面整体误差 |
| Point-to-Plane P95 | 离群及局部异常 |
| Plane Normal Error | 平面方向 |
| Plane Separation Error | 已知平面间距 |
| Edge Double-Image Distance | 结构重影 |
| Repeat Scan Difference | 重复扫描一致性 |
| Geometry Coverage | 有效几何覆盖率 |

特别注意：

每一项几何指标都要说明使用的参考数据。

不能用一个已经漂移的地图作为另一个漂移地图的真值。

建议保留独立测量平面和已知尺寸结构。

## 13.3 纹理质量

针对 Bright_Screen_Wall：

- 留出图像重投影残差。
- 文字边缘位置误差。
- 笔画过渡宽度。
- 重影两层间距。
- 多视角 RGB 一致性。
- 遮挡边界错色率。

建议在墙面上定义固定 ROI，统一正射投影分辨率和评价掩码。

不要跨不同虚拟机位或不同掩码直接比较梯度数值。

## 13.4 模型完整性

评价：

- 有效表面覆盖率。
- 空洞数量和面积。
- 重复表面比例。
- 错误融合区域。
- 纹理有效覆盖率。
- 原始点云至最终地图的保留率。

完整性和精度必须分开报告。

一个点数很多的模型，不一定比点数少的模型更加准确。

---

# 第十四部分：实验管理与数据归档

## 14.1 每一轮实验目录

建议：

```text
/home/ywj/slam_data/output/e_YYYYMMDD/
│
├── bright/
│   ├── e00_data_audit/
│   ├── e01_factor_tests/
│   ├── e02_synthetic/
│   ├── e03_pose_recovery/
│   ├── e04_geometry_ba/
│   ├── e05_visual_geometry/
│   ├── e06_photometric/
│   ├── e07_calibration/
│   ├── e08_global/
│   └── e09_reconstruction/
│
├── retail/
├── rtk/
├── ntu/
│
└── reports/
```

## 14.2 每个 Run 必须保存

```text
run/
├── manifest.json
├── config.yaml
├── calibration.yaml
├── runtime_info.json
├── git_commit.txt
├── binary_hashes.json
│
├── input_audit/
│   ├── sensor_counts.json
│   ├── timestamp_audit.csv
│   └── frame_association.csv
│
├── trajectory/
│   ├── initial.tum
│   ├── optimized.tum
│   └── keyframes.csv
│
├── optimization/
│   ├── factor_stats.csv
│   ├── cost_history.csv
│   ├── covariance_stats.csv
│   └── optimization_summary.json
│
├── maps/
│   ├── initial.pcd
│   ├── optimized_geometry.pcd
│   └── colored_map.pcd
│
├── evaluation/
│   ├── trajectory_metrics.json
│   ├── geometry_metrics.json
│   ├── texture_metrics.json
│   └── completeness_metrics.json
│
└── validity.json
```

必须做到：

- 所有实验可追溯。
- 所有地图可从原始数据重新生成。
- 无效轮自动标注。
- 轨迹和点云口径明确。
- 失败实验也保留摘要。
- 不依靠人工选择有利的运行结果。

初期不要保存所有中间图像和大体积 NPZ。日志优先保存充分的数值诊断和可复现参数。

---

# 第十五部分：阶段实施计划与验收门槛

建议按以下阶段实施。

| 阶段 | 核心交付物 | 进入下一阶段的条件 |
|---|---|---|
| E0 | 数据时序审计 | 原始数据可追溯 |
| E1 | 数学模型和因子测试 | Jacobian 与残差正确 |
| E2 | 合成数据恢复 | 已知位姿扰动可恢复 |
| E3 | 固定观测非线性恢复 | 真实观测具备可验证收敛能力 |
| E4 | 几何局部 BA | 相比初始轨迹得到稳定几何收益 |
| E5 | 视觉几何联合优化 | 视觉因子提供独立收益 |
| E6 | Direct Photometric BA | 留出图像及纹理配准改善 |
| E7 | 标定精化 | 留出数据改善且参数可观测 |
| E8 | 全局优化 | 闭环和重复区域几何改善 |
| E9 | 最终重建 | 彩色模型完整且几何可靠 |
| E10 | 综合对比 | 多数据集结果可重复 |

## 15.1 最重要的阶段性决策门槛

### 进入局部 BA

必须证明：

- 因子数学正确。
- 人工位姿扰动可恢复。
- 局部几何误差能够改善。
- 优化结果不是由异常帧拒绝制造的。

### 进入直接光度 BA

必须证明：

- 联合几何优化已经稳定。
- 视觉几何因子可以正常运行。
- 留出图像有明确的评价方法。
- 光度模型没有系统性曝光问题。

### 进入全局优化

必须证明：

- 局部窗口优化可靠。
- 关键帧之间具有稳定数据关联。
- 子地图配准可以独立验证。
- 地图更新不会丢失原始数据来源。

### 宣布 E 超越 FAST-LIVO2

至少需要：

1. 多个具有代表性的测试场景。
2. 独立测量或留出数据。
3. 多次重复运行。
4. 几何和纹理两个维度分别获得收益。
5. 没有明显牺牲模型完整性。
6. 改善幅度超过实验自身的重复性误差。

不能因为 Bright_Screen_Wall 的文字看起来更集中，就宣布 E 已经全面超过 FAST-LIVO2。

---

# 第十六部分：首轮实际开发任务清单

建议把下一阶段拆成以下具体任务，直接交给研发 Agent 执行。

## E-001：建立项目目录和构建包

- 创建 `solution_e_high_precision_mapping/`。
- 创建 `super_livo_mapping_e`。
- 编写 package.xml 和 CMakeLists.txt。
- 接入 Eigen、OpenCV、Ceres、PCL。
- 配置 GTest。
- 建立基础 SE3 数据类型。
- 建立 `e_reconstruct` 空入口。

验收：Release 构建成功，所有测试通过，现有 A/B/C/D 不受影响。

## E-002：实现原始数据读取与审计

- 支持 ROS 2 Bag。
- 保留消息序号和原始时间戳。
- 读取 Livox 点时间。
- 读取 IMU。
- 读取 Camera 图像和曝光信息。
- 建立传感器时钟域。
- 生成数据清单。
- 实现确定性数据回放。

验收：同一 Bag 多次读取，得到完全一致的观测序列和时间对应关系。

## E-003：实现统一坐标和时序体系

- 统一 IMU、LiDAR、Camera 外参表示。
- 统一左扰动和右扰动约定。
- 实现时间转换。
- 实现任意时刻轨迹查询。
- 实现扫描逐点时间管理。
- 完成旧扫描复用相关测试。

验收：人工构造运动时，任意时间的点云转换和相机投影结果符合真值。

## E-004：实现 IMU 预积分

- 独立实现预积分。
- 实现协方差传播。
- 实现 Bias 修正。
- 实现 Jacobian。
- 建立合成数据测试。

验收：预积分结果与已知运动一致，Jacobian 数值验证通过。

## E-005：实现 LiDAR 几何因子

- 建立局部平面地图。
- 建立点面关联。
- 实现点面残差。
- 实现测量协方差。
- 实现鲁棒核。
- 完成数值 Jacobian 测试。

验收：已知平面和已知位姿扰动可以被正确恢复。

## E-006：实现基础局部优化器

- 建立关键帧状态。
- 建立 IMU 因子。
- 建立 LiDAR 因子。
- 使用 Ceres 构造优化问题。
- 固定首帧或明确使用等价规范先验，消除全局刚体规范自由度。
- 保存优化过程。

验收：同一数据的初始轨迹和优化轨迹可比较，已知扰动恢复通过。

## E-007：实现视觉几何因子

- 复用可靠的特征跟踪经验。
- 建立多帧特征观测。
- 建立三维地标初始化。
- 实现多关键帧重投影因子。
- 允许历史关键帧参与优化。

验收：加入视觉后能够在留出图像和几何参考上表现出可量化收益。

## E-008：实现光度 Patch 原型

- 建立参考 Patch。
- 实现金字塔。
- 实现平面辅助 Warp。
- 实现 Gain/Bias。
- 实现多像素残差。
- 实现单窗口优化。

验收：固定观测集下能够正确恢复人工位姿扰动，并改善留出图像残差。

## E-009：实现优化后重新建图

- 保留原始扫描。
- 使用优化轨迹查询每点位姿。
- 重新执行去畸变。
- 重新生成世界坐标。
- 融合局部地图。
- 输出几何 PCD。

验收：历史位姿修改后，所有相关扫描都可以重新生成，不能留下旧轨迹生成的幽灵层。

## E-010：建立标准实验和对照报告

- 接入 Bright_Screen_Wall。
- 接入 Retail_Street。
- 接入 RTK-SLAM。
- 接入 FAST-LIVO2 对照。
- 自动生成轨迹、几何及纹理报告。

验收：实验可重复、可比较、可追溯。

---

# 第十七部分：明确禁止的研发行为

以下行为不应出现在 E 的研发过程中：

1. 用当前位姿直接覆盖历史点云的世界坐标。
2. 丢失原始扫描和逐点时间戳。
3. 将不同状态时刻的因子直接拼接。
4. 将同一传感器观测重复作为独立因子计算。
5. 在多个标定参数尚不可观测时同时自由优化。
6. 用训练图像残差下降代替留出图像验证。
7. 用颜色平滑降低 RGB 方差冒充几何改善。
8. 通过大量拒绝困难帧改善最终画面。
9. 通过 Sim(3) 自由尺度对齐掩盖尺度误差。
10. 在局部 BA 尚未稳定时引入复杂回环。
11. 未验证 Jacobian 就开展完整场景优化。
12. 不同轨迹分支、不同扫描覆盖的 PCD 直接比较。
13. 为了增加地图点数而放宽错误扫描复用。
14. 直接把 B 的 ESKF 当成 E 的最终后端。
15. 修改现有 D 的 FAST-LIVO2 算法或运行基线来迁就 E。

---

# 第十八部分：E 的最终技术路线与优先级

综合上述设计，我建议 E 分成三条研发主线，但按照依赖关系逐步推进。

### 主线一：高精度几何联合优化

这是 E 的第一核心。

IMU 预积分 + LiDAR 几何因子 + 多关键帧联合优化 + 优化轨迹重新去畸变。

必须优先完成。

### 主线二：直接视觉光度优化

这是 E 与现有 B 拉开技术差距的核心。

参考 Patch + 平面 Warp + 多层光度优化 + 多帧联合 BA。

必须建立在主线一的稳定基础上。

### 主线三：全局建模和纹理重建

全局回环、子地图优化、重新建图、多视角纹理融合。

这是最终实现高精度三维模型的必要扩展，但不属于第一版的前置任务。

## 最终建议的实施顺序

```text
项目和数据体系
       │
       ▼
数学与因子验证
       │
       ▼
合成数据人工位姿恢复
       │
       ▼
IMU + LiDAR 局部联合优化
       │
       ▼
视觉多帧几何联合优化
       │
       ▼
直接光度 Patch BA
       │
       ▼
时空标定精化
       │
       ▼
全局位姿图和回环
       │
       ▼
优化轨迹重新去畸变
       │
       ▼
高精度几何融合
       │
       ▼
多视角颜色融合
       │
       ▼
完整高精度三维模型
```

---

# 第十九部分：第一阶段的最终交付要求

E 第一阶段不要求生成完整的高精度彩色建筑模型。

只要求交付一个能够真正运行和验证的局部联合优化原型。

最终应该拥有：

1. 完整的独立项目包。
2. 可确定性读取 ROS 2 Bag 的数据系统。
3. 完整的 IMU 预积分。
4. 完整的扫描和图像时间对应。
5. 可查询任意时刻的连续轨迹。
6. LiDAR 点面因子。
7. 多帧视觉重投影因子。
8. Ceres 局部 Batch Optimizer。
9. 人工位姿扰动恢复测试。
10. 初始轨迹和优化轨迹对照。
11. 使用优化轨迹重新生成的局部几何点云。
12. 对照 Super-LIO 和 FAST-LIVO2 的局部几何评测报告。

**第一阶段的成功标准：**

在固定原始观测集、固定标定和固定初始轨迹的条件下，E 的联合优化可以通过非线性人工位姿恢复测试，并在独立几何或图像留出评价上表现出可重复的改善。

如果这一阶段不能证明，就不应该继续叠加直接光度 BA、回环和复杂纹理模型。

---

## 项目总体结论

E 不应该成为另一个不断增加滤波器功能的 LIVO 分支，而应该成为一个真正面向高精度三维重建的多传感器联合优化系统。

技术上的核心改变有三点：

**第一，历史状态可以被重新优化。**

不再局限于逐帧 ESKF 更新，而是允许多帧观测共同修正过去的轨迹。

**第二，所有地图都能够从原始观测重新生成。**

地图不再是不可修改的世界坐标点云集合，而是可以根据优化轨迹和观测关系重新计算的重建结果。

**第三，几何、光度和全局一致性共同参与最终建模。**

不再把彩色点云的清晰程度作为地图精度的替代指标，而是分别优化和验证几何与纹理。

长期目标是在相同数据、相同标定和独立测量参考条件下，证明 E 在几何精度、纹理配准和模型完整性上超过现有 FAST-LIVO2。

这应该是方案 E 的最终技术定位。