# 方案 A：极致轻量化（Super-LIO + KLT + Colorizer）

> **2026-12 当前有两条运行口径，不能混称同一个“A 已验证结果”：**
> 1. **单体 Super-LIO A**：`visual_a_app` 进程内消费 LIO 位姿/点云，可选视觉更新或 ESKF 注入；
>    `production/color-only` 默认只跑彩色链路，不运行 KLT/深度/重投影更新。
> 2. **FL2 split A**：`a_pipeline_factor_exporter` 运行同一套 VisualPipeline，输出重投影或 6D
>    因子，由 `fl2_lio_node` 决定是否注入；这是近期 Retail/Bright 完整回放使用的口径，详见 §10。
>
> **2026-12-16 更新：** 单体 `visual_a_app` 默认 `visual-debug + update.enable=true +
> inject=true/staged`，ESKF 位姿观测在 dense/map commit 前同步提交。四路产品的几何和相机
> 必须共用在线轨迹；02/03 使用 `color.geometry_use_own_odom=true`，详见 §11。
>
> 早期 NTU VIRAL `eee_03` 的 ATE 0.221 m 与退化走廊结论只适用于当时的单体版本；状态回灌链路
> 虽已打通，但未表现出有效纠正力（同 bag |A−LIO|≤0.7 m），详见 §8。当前彩色输出默认不做
> 无条件 1 cm 体素时间中位回填，避免抹平文字和细纹理；`median_voxel_size` 默认 0。

## 1. 目标与边界

- 定位主干仍是 Super-LIO（ESIKF + OctVox），不改滤波器结构、不改地图结构。
- 新增两件事：**彩色点云**（与定位解耦）与**轻量视觉约束**（退化时参与更新）。
- 不引入完整 VIO、不引入滑窗优化器、不移植 FAST-LIVO2 视觉地图。

## 2. 系统架构

```
MID360 + IMU ──► Super-LIO（传播 / LiDAR 更新 / OctVox）
                        │
                        │ 当前位姿、局部地图
                        ▼
             轻量视觉前端（FAST + PyrLK）
                        │ 特征轨迹 + 跟踪质量
                        ▼
             深度关联（LiDAR 局部地图）
                        │ 带深度的 2D-3D 观测
                        ▼
             重投影约束 → 退化门控 → 视觉更新（可选）
                        │ 增量 dx（交由宿主 ESIKF 注入）
                        ▼
                  Super-LIO 原有 ESIKF

图像 + 点云 + 位姿 ──► Colorizer ──► 彩色点云（与视觉定位完全独立）
```

## 3. 目录结构与模块职责

```
solution_a_lightweight/
├── super_livo_visual_a/                  # 视觉前端 + 约束 + 更新适配
│   ├── include/super_livo_visual_a/
│   │   ├── frontend/klt_frontend.hpp     # KltFrontend：灰度金字塔 / FAST / PyrLK / 前后向一致性
│   │   ├── constraint/depth_association.hpp      # LidarDepthAssociation：特征 ↔ LiDAR 深度
│   │   ├── constraint/reprojection_constraint.hpp # ReprojectionConstraint：残差与 H/b
│   │   ├── constraint/degeneracy_gate.hpp         # DegeneracyGate：退化等级 → 视觉权重
│   │   ├── update/visual_update.hpp               # VisualUpdate：仅适配，不持有滤波器
│   │   └── pipeline/visual_pipeline.hpp           # VisualPipeline：ROS 无关的单体流水线
│   ├── src/                              # 与头文件一一对应的实现
│   ├── src/app/visual_a_app.cpp          # 单体入口：LIO 主干 + 视觉支路同进程
│   ├── config/                           # 各数据集支路参数（/** + super_livo_visual 分支）
│   └── launch/run_a.launch.py            # 单体启动
└── README.md
```

彩色点云是独立包 [`../pointcloud_colorizer`](../pointcloud_colorizer/README.md)，
与定位主干解耦、A/B 共用，本方案不再单列目录。

A/B 共用的纯算法（退化签名映射、各向异性先验、重投影方差模型）在
[`../common/super_livo_common`](../common/super_livo_common/README.md)；
改这些口径时**只需改一处**，两端同步生效。

## 4. 关键接口约定

| 接口 | 输入 | 输出 | 说明 |
| --- | --- | --- | --- |
| `KltFrontend::process` | 去畸变灰度图 + 时间戳 | `TrackResult` | 只跟踪，不碰位姿 |
| `LidarDepthAssociation::associate` | 特征 + `T_wc` | `FeatureDepth` | 深度来自 LiDAR，视觉不恢复尺度 |
| `ReprojectionConstraint::build/accumulate` | 特征 + 深度 + `T_wc` | 残差块 / `H,b,cost` | `r = z - π(K·T_CW·P_W)` |
| `DegeneracyGate::evaluate` | 退化度、跟踪数、分布、残差、条件数、可观测性 | `GateDecision` | 决定视觉是否/以多大权重参与 |
| `VisualUpdate::apply` | 法方程 + 门控 | `dx` | 由 Super-LIO ESIKF 注入并更新协方差 |
| `ColorizerPipeline::process` | 点云 + 每点时间戳 + 图像缓存 + 位姿缓存 | `ColoredPoint[]` | 视觉定位关闭时仍可用（见 [colorizer README](../pointcloud_colorizer/README.md)） |

## 5. 与 Super-LIO 的接入点

`super_lio` 只当**公共库**用：`find_package(super_lio REQUIRED)` + 链接 `super_lio::lio`，
不复制、不改 Super-LIO 源码。方案 A 自己是完整可执行 `visual_a_app`（同进程内
Super-LIO 主干 + 视觉支路），与纯 LIO 的 `super_lio_node` 互不影响。

- 传播 / LiDAR 更新 / 地图：`third_party/Super-LIO/src/super_lio/include/lio/ESKF.h`、`super_lio.h`、`include/OctVoxMap/OctVoxMap.hpp`，**保持不改**。
- 视觉更新：在 LiDAR 更新之后、地图插入之前插入一次可选更新；`VisualUpdate` 只返回增量，由宿主注入。
- 地图插入顺序按原逻辑执行，方案 A 不引入延迟提交（该问题在方案 B 处理）。

视觉约束写回 ESKF 只有两种合法形态，两者都在同一进程内完成：

| 形态 | 用法 | 当前状态 |
| --- | --- | --- |
| 状态回灌 | 视觉修正只更新 A 自己的修正轨迹缓存，LIO 侧不动 | 可选（§8.2 `update.reinject`），默认 false |
| 代码级注入 | `SuperLIO::ExternalObserve()` → `ESKF::UpdateObserve(...)` | 单体 A 默认 `inject=true`、`inject.mode=staged`；其他模式可显式关闭。B 使用 `UpdateObserveFull`（见 [B README §5.1](../solution_b_tight_coupled/README.md)） |

`inject` 与 `update.reinject` 互斥，同时为 true 会拒绝启动。`inject` 还要求
`runtime.mode=visual-debug`；production/color-only 会强制关闭 ESKF 注入。

不通过话题把位姿"灌回" LIO：那是外部回灌，会破坏 LIO 自己的观测更新语义。

## 6. ROS2 接口（单体 `visual_a_app`）

单体进程只有一个节点（ROSWrapper，节点名 `super_lio`）。LIO 主干→视觉支路通过
`SuperLIO::onLioOutput` / `onDenseCloud` 钩子与 `degeneracySnapshot()` 快照**进程内直推**
（位姿、世界系云、当帧体素云、退化签名），不存在任何 `lio/*` 话题回环；旧多 node
（`visual_a_node`）与 `super_livo_visual.lio_source` 对照开关已删除。

| Topic | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/left/image_raw`（`image_topic`） | `sensor_msgs/Image` | 订阅 | 唯一外部视觉输入；bgr8 零拷贝浅拷贝 Mat + 消息 ConstSharedPtr keepalive 入队，其他编码退化为一次 toCvCopy |
| `/imu/imu` | `sensor_msgs/Imu` | 订阅 | LIO 主干输入（Super-LIO 自带） |
| `super_livo_visual_a/odom` | `nav_msgs/Odometry` | 发布 | 修正后轨迹 |
| `super_livo_visual_a/path` | `nav_msgs/Path` | 发布 | |
| `super_livo_visual_a/colored_cloud` | `sensor_msgs/PointCloud2` | 发布 | Colorizer 输出 |

线程化（参照原版 Super-LIO 的 IO/计算分离，避免回调阻塞）：

- **ROS 回调线程**：只做消息→事件转换，`submit*` 入有界队列（cap 2048，满则丢最旧并计数）；
- **流水线工作线程**：去畸变/KLT/深度关联/更新/着色全部在此；`flush()` 走 barrier promise（30 s 超时）；
- **落盘线程**：彩色地图增量分段（ColorSegment）移交独立线程写盘，不阻塞计算；
- 退出统一走 `shutdownAndSave()`（幂等 call_once：停线程→排空→同步存盘→关轨迹文件），
  `on_shutdown` 钩子与 `spin()` 返回后各调一次兜底。

标定源覆盖：`loadPipelineOptions` 末尾按 `calib.camera_intrinsic_yaml` /
`calib.fast_calib_result`（全名 `super_livo_visual.calib.*`）读取共用 loader
（`../common/super_livo_common/include/super_livo_common/calibration_source.hpp`），
intrinsic.yaml 内参+畸变、FAST-Calib 外参 Rcl/Pcl 成功则覆盖数据集 yaml 的
`cam_*`/`Rcl`/`Pcl`，留空/失败沿用本文件。规则见根 README「参数文件规范」。

## 7. 实施阶段与验收

| 阶段 | 内容 | 验收 |
| --- | --- | --- |
| A1 | Colorizer 独立实现 | 静态颜色对齐；飞行不拖影；边缘无明显错色 |
| A2 | FAST + KLT 前端 | 输出轨迹与质量；楼梯间数据可离线回放 |
| A3 | LiDAR 深度辅助 2D-3D 更新 | 普通场景不劣化；退化场景航向漂移可观测地改善 |
| A4 | 退化门控与权重调优 | 视觉失效时能自动回退到纯 LIO 行为 |

> 当前 `visual_a_params.yaml` 默认 `runtime.mode=visual-debug`、`update.enable=true`、
> `update.reinject=false`、`inject=true/mode=staged`。`visual_a_move*.yaml`、
> `visual_a_ntu.yaml` 等数据集专用文件仍可能保留各自的覆盖值，运行时以实际加载顺序和
> `experiment_overrides.txt` 为准。纯 LIO/只染色必须显式设置
> `update.enable=false`、`inject=false`；需要本地修正轨迹而非 ESKF 时设置
> `inject=false`、`update.reinject=true`。
> `production` 不运行 KLT/深度/重投影/更新；`color.enable_output=false` 时连彩色点云链路也关闭。
> `color.undistort=true` 保持针孔模型与去畸变图一致；若同时设置
> `color.raw_distorted_sampling=true`，production/color-only 不再整图 remap，而是在每个
> 雷达点采样时做正向畸变映射。该选项目前仅验证功能等价与退出安全，画质收益未证实，默认 false。
> `debug.enable` 是总开关，`debug.visual/pose/texture_dump/timing` 是子开关。
> 轨迹默认分别写 `lio_<seq>.tum`（原始 LIO）与 `visual_<seq>.tum`（A 输出）。
> 本文所有参数名均为 params 文件里 `super_livo_visual:` 分支内的**短名**（省略前缀写法），
> 真实参数名与 `-p` 覆盖要带 `super_livo_visual.` 前缀，规则见根
> [README「参数文件规范」](../README.md#参数文件规范ros-2-params-yaml)。

## 8. 退化对抗（当前实现与结论）

纪律：不自造退化检测，只消费 Super-LIO（ros2 分支 `exp/degeneracy-adaptive`）的退化签名
（旧 `/lio/degeneracy` 话题，单体化后经 `degeneracySnapshot()` 钩子进程内直取）；Super-LIO 在裁剪输入下不可复现（B 侧 8 次重复跑实测 LIO 终点
14~794 m），一切对照只看同 bag 内逐点 |VIS−LIO| 与多跑分布，不引用单次绝对值。

与官方 FAST-LIVO2 的逐维度差异、以及 RK3588 实机上怎么绑核/比指标，见根
[README「与官方 FAST-LIVO2 的差异」与「RK3588 实机对比测试」两节](../README.md)。

### 8.1 退化门控真度量

- 严重度对数映射：`sev = log(cond/gate.cond_lo) / log(gate.cond_hi/gate.cond_lo)`，默认
  `cond_lo=35`、`cond_hi=10000`。本数据集健康段 cond_t≈25~40 → sev≈0；旧默认 10/100 会把
  cond_t≈33 误映射成 sev≈0.5，导致健康段无端松开先验（已修）。
- 完全退化（`n_effect=0`，cond=1e12）由 `axes>0 || active` 硬触发直接置 sev=1，不走映射。
- 签名超时 `gate.degen_timeout`（1.0 s）内未收到则视为无签名，按健康处理。

### 8.2 状态回灌 `update.reinject`（默认 false，与 inject 二选一）

`reinject` 与 ESKF `inject` 只能二选一。当前实现把原始 LIO 与视觉修正分开保存：

- 原始 LIO 位姿是绝对修正的参照；视觉残差/深度/T_wc 与 `dx` 使用同一个求解基准
  `T_wl_solve`：普通模式含 `pose_offset_`，`reinject` 查修正缓存，`inject` 用当前 LIO。
- `correction_cache_` 按曝光时刻保存相对原始 LIO 的**绝对修正**；首节点前为单位修正，
  节点间旋转 slerp、平移线性插值，末节点后保持，不外推衰减。
- 接受更新时在 `T_wl_solve` 上施加本次 `dx`，再写回 `T_out·T_lio_raw⁻¹`；
  未接受的视觉帧保留 `T_wl_solve`，避免丢失已有修正后跳回原始 LIO。
- ESKF `inject` 只传本次新增量 `T_out·T_solve⁻¹`，不能重复注入历史绝对修正；
  该模式不叠加、不更新也不衰减 A 自己的 `pose_offset_`，后续状态以 LIO/ESKF 为准。
- 既不 `reinject` 也不 `inject` 时，使用可选的 `pose_offset_` 持久偏移与各向异性衰减；
  production 不运行视觉更新，因此两条修正路径都不会改变原始 LIO 轨迹。

### 8.3 实验结论（NTU eee_03 走廊裁剪，Y_HALF=1.2）

- A 终点误差 98.4 m vs 同 bag Super-LIO 102.9 m，全程 |A−LIO|≤0.7 m：**回灌链路通了，
  但没有产生纠正力**。
- 根因在约束质量：走廊段大量帧 `mode=0`（判健康不更新）或 `mode=3`（重投影 rmse 2~4 px
  超 `gate.max_reprojection_rmse=3.0` 拒绝、cond 达 1e5），可用约束 n=0~33 太少。
- 日志判据：视觉帧行 `tracked=x/y n= spread= rmse= bias= cond= deg= mode= w= <原因> | 耗时 ms:`；
  退化状态行 `退化状态: sev= dir= 修正=mm(沿u) | 持久偏移=mm(沿u) °`。
- 候选改进（未实施）：放宽 rmse 拒绝门槛、增加退化段特征配额、或借用 B 的历史锚点式
  绝对约束替代逐帧 LiDAR 深度关联。

## 9. 与 Super-LIO / FL2 LIO 的分组图像组合（可选）

新增适配只位于本方案目录；D 的 `ws_src`、消息、launch、FL2/Super-LIO 算法源码均不修改。
普通 A 构建仍为默认关闭，只有显式打开组合选项并 source D 工作区后才依赖
`fast_livo_split_msgs`。

### 9.1 构建

```bash
source /opt/ros/humble/setup.bash
source third_party/Super-LIO/install/setup.bash
source install/setup.bash
source solution_d_fastlivo2/ws/install/setup.bash
cmake -S solution_a_lightweight/super_livo_visual_a \
  -B build/super_livo_visual_a -DSUPER_LIVO_BUILD_COMBO=ON -DBUILD_TESTING=ON
cmake --build build/super_livo_visual_a \
  --target a_lio_image_node a_fl2_pose_bridge \
            test_factor_snapshot test_fl2_pose_bridge test_lio_image_mapping -j1
```

### 9.2 单组运行

`scripts/run_combo_group.sh` 依次启动所选 LIO、A 图像宿主、可选 FL2 修正桥与 TUM 录制，
回放同一 bag，并只清理本轮 PID。

```bash
# Super-LIO + A m 维观测，不回注
GROUP=superlio IMAGE=a INJECT=false PLAY_SECONDS=35 RATE=1.0 \
ROS_DOMAIN_ID=184 TAG=super_a1 \
solution_a_lightweight/super_livo_visual_a/scripts/run_combo_group.sh

# Super-LIO + A m 维观测，允许现有 D 桥注入
GROUP=superlio IMAGE=a INJECT=true PLAY_SECONDS=35 RATE=1.0 \
ROS_DOMAIN_ID=185 TAG=super_inject1 \
solution_a_lightweight/super_livo_visual_a/scripts/run_combo_group.sh

# FL2 + A 图像，不启动 6D 修正桥/VIO
GROUP=fl2 IMAGE=a POSE_BRIDGE=false ENABLE_FL2_VIO=false \
PLAY_SECONDS=60 RATE=0.5 ROS_DOMAIN_ID=190 TAG=fl2_a1 \
solution_a_lightweight/super_livo_visual_a/scripts/run_combo_group.sh

# FL2 + A 6D 修正帧桥 + 未修改 fl2_vio_node
GROUP=fl2 IMAGE=a POSE_BRIDGE=true ENABLE_FL2_VIO=true \
PLAY_SECONDS=140 RATE=0.2 START_OFFSET=30 ROS_DOMAIN_ID=193 TAG=fl2_bridge1 \
solution_a_lightweight/super_livo_visual_a/scripts/run_combo_group.sh
```

常用变量：`BAG`、`OUT_ROOT`、`OUT`、`FRAME_TOPIC`、`A_FRAME_TOPIC`、`FACTOR_TOPIC`、
`VISUAL_IMG_TIME_OFFSET`、`FL2_IMG_TIME_OFFSET`、`POSE_HISTORY_MAX_GAP_S`、
`POSE_STAMP_SOURCE`、`BRIDGE_WAIT_S`、`SUPER_CFG`、`FL2_CFG`、`FL2_CAM`。
A 宿主与桥统一默认 `pose_stamp_source/frame_stamp_source=image_time`。v3 Super 帧
直接使用显式图像时刻；旧 Super 帧缺少该字段时回退到 header/scan end（二者已在同一
校正时间域）。桥只接受 `KIND_POSE_6D`，会忽略同一话题上的 m 维观测。
桥开启时 A 自动订阅 `/lio/a_combo/frame_raw`，修正后的 `/lio/a_combo/frame` 只供
VIO 等下游消费，避免“A 等桥输出、桥等 A 因子”的循环。`inject` 默认 false；domain
取 `DOMAIN` 或 `ROS_DOMAIN_ID`，必须 ≤232；脚本拒绝已有实验节点的 domain，除非显式
`ALLOW_DIRTY_DOMAIN=1`。输出目录必须不存在，已有目录不会被截断覆盖；manifest 记录
各受管包装进程的退出状态。

### 9.3 因子与坐标口径

- m 维因子：`kind=KIND_REPROJECTION_M`、`body_frame=lidar`、`pose_wb=T_wl`、
  `pose_bc=T_lc`，`stamp=图像 header + img_time_offset`；每个观测保留 feature id、
  固定世界点、去畸变像素 uv、Huber weight 和 variance。
- 6D 因子：`kind=KIND_POSE_6D`，`pose_wb=T_delta`，约定
  `T_target=T_delta*T_current`；`T_delta=T_out*T_solve^-1` 是本帧新增世界左乘量。
  m 与 6D 共用单调 sequence 空间，避免宿主桥按 sequence 去重时碰撞。
- 独立宿主使用 `external_pose_baseline=true`，不累计 A 自己的 `pose_offset_`；
  发布的观测/增量始终相对外部原始 LIO 基准。该开关不表示宿主内存在 ESKF。
- FL2 桥：`T_wl_out=T_delta*T_wl_in`，`T_wi=T_wl_out*T_il^-1`，传播位姿独立左乘；
  只修改 `lidar_pose`、`propagated_pose`、`odom.pose`，其余整条消息保留。

### 9.4 当前验证边界

Retail 短窗已验证 Super-LIO/FL2 帧与 A 图像匹配、m 维因子几何及 Super-LIO 实际注入。
2026-12-06 的最终慢放复测中，FL2 桥真实 `applied=10`（仅桥）和 `applied=13`（同时运行
未修改 VIO），后者 VIO `processed=6`；`processed` 不是修正应用数，也不证明视觉收益。
FL2 LIO-only 在 SIGINT 收尾时也可复现段错误（包装器状态 245/信号 11），因此不能声称
所有进程干净退出；已处理帧和 TUM 写入在崩溃前完成，未修改 D 去规避该问题。
这些结果只用于接口与冒烟验证，**不构成轨迹精度、重影改善、同窗口严格对比或实时性结论**。
FL2 6D 桥是有界位姿辅助，不等价于完整 19D 光度紧耦合，也不重算速度、bias、重力或协方差。
详见 [`../.trae/specs/a-fl2-image-combos/results.md`](../.trae/specs/a-fl2-image-combos/results.md)。

## 10. FL2 split A：近期完整回放口径（2026-12-12）

### 10.1 与单体 A 的差别

- 宿主是 `solution_d_fastlivo2/ws_src/visual_factor_adapters` 的
  `a_pipeline_factor_exporter`，LIO 是 `fl2_lio_node`；不是 `visual_a_app`，也不是
  Super-LIO 的 OctVox 主干。
- `a_export.factor_mode=reprojection` 输出 m 维重投影因子，`pose6d` 输出有界 6D 位姿增量；
  `require_a_accepted=true` 时只发布通过 A 门控的帧。`INJECT=false` 为 evaluate-only，
  不把因子写入后端。
- 曝光时刻位姿、未来位姿等待、历史位姿间隔、因子年龄和队列时延均有独立门限；
  逐帧诊断由 `a_export.diagnostics_csv` 指定。完整实验脚本位于
  `/home/ywj/slam_data/output/a_current_20261211/run_a.sh`（实验辅助脚本，不是生产入口）。
- split adapter 会按 factor 模式设置 `visual_localization_enabled` / `update.enable`；
  单体 YAML 中 `update.enable=false` 不能直接用来推断 split A 不运行视觉。

### 10.2 Bright 全段基线（不是 ATE 结论）

运行：`a_bright_full_base2_r05`，完整 bag 66.68 s、0.5× 回放，提交 `b81e230` 加当时未提交
工作区改动，运行 ELF SHA256 已记录并核验。

- 565 个有效视觉帧，接受/发布 286 帧，50,939 条有效约束；重投影 RMSE 中位 2.946 px。
- 图像队列等待中位 35.19 ms、P95 200.69 ms；`image_process_ms` 中位 21.18 ms；
  排队超时丢弃 0。上述耗时不是端到端定位延迟或跨机性能基准。
- 轨迹 582 个位姿、66.30 s；pre/post 位置差中位约 0、最大 0.70 mm。没有独立真值，
  不宣称绝对 ATE，也不把 pre/post 差当作精度提升。
- 彩色 PCD 8,226,135 点，另有未染色点 6,022,850；完整二进制 payload、有限 XYZ、
  RGB 与 alpha 均通过校验。SIGINT 后 LIO 进程段错误属于已知收尾问题，不影响已落盘 PCD，
  但不能记为“所有进程干净退出”。

### 10.3 文字重影与颜色增强边界

- 2026-11-29 的排查已区分两类问题：**取色位姿不一致**与**同一墙面的几何分层**。
  仅修改颜色或投影不能把已经分层的几何重新合并。
- `color.photo_refine` / `color.photo_map_anchor` 是旧版保留下来的实验入口：前者做帧间
  光度对齐，后者以累积或冻结的灰度颜色地图为锚。默认均为 false；当前实现中
  `photo_map_anchor` 本身就会把修正位姿传给世界点累积（`photo_refine_geometry` 不是
  额外前置条件），因此必须单独检查几何是否被改变。它不是 FL2 后端轨迹修复。
- 离线 `mv16`（1 cm 体素、最近 16 个视角、RGB 离群阈值 45）只替换少量明显错色点。
  Bright 全段 9 张留出图的平均 RGB 误差下降，但墙面文字仍有双影；**平均色误差下降不等于
  笔画更清晰，不据此推荐为文字场景默认处理**。
- NN 借色只在邻近已染色点时补齐空洞，不修复重影。Bright 的 5 cm 离线 NN 可补入约
  503 万点，但可能复制错位文字颜色；补洞云必须与主云分开命名，不能覆盖原始测量。
- 离线全墙 `knn3` 选近邻三视角中位数计算量约数分钟，且不是在线实时模块；用户已决定
  取消该方向，不纳入默认管线。

### 10.4 2026-12-12 后续单变量筛查结果

以下均为 Bright 全段、0.5× 回放，只作可见效果筛查；每次 LIO 轨迹并不相同，**不是严格
同轨迹 ON/OFF 对照**，不能把跨运行差异全部归因于颜色开关。

| 实验 | 结果与处置 |
| --- | --- |
| `photo_refine=true, photo_map_anchor=true` 第一遍 | 8,931,254 彩色点；文字区强边缘比例 0.267→0.274，双影未明确消除，不保留为推荐配置 |
| 同配置 + 第一遍 PCD 作为 `photo_anchor_pcd` 的冻结第二遍 | 9,062,824 点；强边缘比例 0.265，未超过第一遍，停止该方向 |
| `pcd.map_dedup_voxel=0.01` | 彩色点降至 2,081,852，文字覆盖 99.4%→62.9%，大量缺笔画；**否决 Bright 使用 1 cm 先到先得去重** |
| `color.use_factor_pose=false`，外部因子注入保持开启 | 7,853,934 点；强边缘比例 0.295，但目检仍有重影，未形成明确收益，不据此切换默认 |

`cam_query.csv` 显示因子取色位姿相对 LIO 的修正量 P95 约 2.55 mm / 0.031°，不是
当前厘米级墙面分层的主要来源。三次运行与基线的原始轨迹配对差中位约 2–3 cm、
P95 约 13–19 cm（未做空间对齐，不是 ATE），进一步说明不能用不同回放的点数或
文字外观直接证明某个颜色参数有效。

墙面 ROI 的每云独立平面拟合中，A 文字区法向残差 P90 约 13.8 mm，旧 B 约 13.0 mm；
该全段统计差异不大，后续应按采集时间段检查墙面整体错位，而不是只看全段总散布。

固定同一份 A 点云、同一条轨迹和同一批图像，仅扫描曝光时间偏移
`[0.00, 0.05, 0.10, 0.15, 0.20] s`：0.10 s 的平均文字投影距离最好
（中位距离约 2.20 px，4 px 内比例约 66.5%），0.05/0.15 s 分别约 2.50/2.95 px，
0.00/0.20 s 增至约 3.37/3.70 px。分时段最优值并不相同（18.25 s 附近偏 0–0.05 s，
38.25 s 附近偏 0.15–0.20 s），因此不修改全局 `img_time_offset=0.1`，也不把
局部差异解释成固定时钟标定误差。结果见
`runs/a_bright_full_base2_r05/time_offset_text/offset_metrics.json`。

在同一投影上继续搜索每帧 ±20 px 的二维平移，最优 `dx` 随视角在 −13～+8 px 间变化，
且只能部分降低文字距离，说明残差不是单一全局图像/位姿平移；该平移仅用于诊断，
不能作为点云修复。结果见同目录 `projection_shifts.json`。

### 10.5 后续优化判据

优先使用**同一轨迹/同一几何点集**的墙面正交渲染、局部笔画和留出图像检查，而不是只看
全图平均 RGB 或点数。任何视觉/位姿改动都应单变量、串行回放并输出完整彩色 PCD；
没有同配置 ON/OFF 对照时，不把跨运行差异归因于某个参数。旧版 Super-LIO 的 Bright
结果、B 的轨迹和 FL2 split A 的结果必须分开标注。

### 10.6 2026-12-12 时间分片、状态更新与无注入对照

本轮只增加运行/离线分析脚本，并临时加入一个**默认关闭**的 LIO 逐迭代诊断；未修改
估计器参数、因子权重或颜色逻辑。诊断补丁曾加在
`third_party/FAST-LIVO2-ROS2/src/voxel_map.cpp`，通过 `LIO_SOLUTION_TRACE=/path/to.jsonl`
记录帧号、迭代号、有效点数、平均残差、`solution`、`HTz[0:6]` 和 6×6 位姿块特征值。
采样后已将该源码及实验二进制恢复到诊断前状态；补丁保存在
`a_current_20261211/lio_solution_trace_diagnostic.patch`，需要时可重新应用。
诊断本身不改变状态更新，但写日志会增加 I/O，诊断轮不能用于画质排名。

时间口径必须分开：`a_frame_diagnostics.csv` 是图像头/曝光时间，`cam_query.csv`
是实际取色的 LIO/曝光时刻，`pre/post.tum` 是扫描后验位姿；早期以“13.25/38.25/48.25 s”
命名的图片使用的是固定留出图相对时间，不等于分片自身时间。按 `cam_query.csv` 和
首条图像头约 `1661405851.4953968` 重算，20 帧分片的实际范围包括：

| 分片（1-based） | 实际取色相对范围 |
| --- | --- |
| 14 | 29.7–31.6 s |
| 19 | 40.1–42.0 s |
| 24 | 50.6–52.5 s |
| 28 | 58.9–60.8 s |

每片约覆盖 2 s，不能把整分片点投影到一张图后的误差当作单帧误差。

`a_bright_full_temporal20b_r05` 输出 32 个分片，完整彩色 PCD 为 8,895,506 点；
二进制 payload、有限 XYZ 和非黑 RGB 校验通过。墙面拟合使用 `x=ay+bz+c`，只观测 x 向
法向残差，**不能发现沿墙面的 y/z 切向滑动**。完整墙/文字区法向绝对残差 P50 为
5.59/5.06 mm、P90 为 14.48/12.98 mm。干净全段 `a_bright_clean_full_r05` 为
8,899,151 点，墙/文字 P50 为 6.00/5.47 mm、P90 为 15.83/14.20 mm；
`a_bright_solution_diag_full_r05` 为 8,933,434 点，墙/文字 P50 为 5.90/5.27 mm、
P90 为 15.22/13.38 mm。三轮都有可见文字重影，因此它不是 parity/分片负载单独制造的。

共同橙色覆盖区的离线二维距离变换配准中，第 24 片相对第 14 片在
`y≈-5.05…-4.35 m` 的零位移 4 px 内比例约 74.9%，搜索 `y=-75 mm` 后约 99.8%。
但这只是正交投影上的描述性配准，可能受重复笔画和局部极小影响，**不能作为轨迹修正**。
固定原图交叉投影还显示：第 14 片在 48.25 s 图上的中位距离约 4.2 px、4 px 内约 48.0%，
第 24 片在同图约 0 px/86.4%；第 24 片在 28.25 s 图上约 6.4 px/35.2%。这支持跨时间
坐标/颜色不一致，但不证明存在一个全局固定的 75 mm 偏移。

状态证据来自 `a_bright_parity_full_r05`（注入）与
`a_bright_noinject_parity_r05`（`INJECT=false`，即 `--evaluate-only`，视觉因子仍计算）：

- 注入轮 658 个相邻后验配对，`imu→lio_after` 位置更新 P50/P95/P99/max 为
  0.45/1.72/2.72/7.03 cm，>3 cm 共 5 次。
- 无注入轮 645 对，对应为 0.51/2.13/4.71/8.28 cm，>3 cm 共 16 次。
- 639 个相同绝对 LiDAR 时间戳上的描述性配对，ON/OFF 中位更新为 0.451/0.509 cm，
  >3 cm 为 5/16 次；关闭注入后 16–17 s 仍有连续大更新。
- 最大 ON 更新位于约 `1661405866.0944545`，`dp≈(+0.002,-0.070,-0.002) m`；
  对应帧没有已应用视觉因子，邻近因子的 `applied_dp` 约 0.014–0.021 mm。
- 实际取色位姿相对同刻 LIO 的修正也很小：全段分片轮最大 5.56 mm/0.066°，
  干净轮 5.26 mm/0.063°，诊断轮 4.34 mm/0.065°（轮次最大值不要求相同）。

这些结果不支持“视觉 pose6 直接拉动造成厘米级跳变”，也不支持“视觉注入是大更新的
必要触发条件”。但 ON/OFF 的轨迹、地图和回放负载不同，parity 两轮在约 28–30 s 后
还出现取色等待/覆盖下降，所以不能据此声称视觉反馈完全无间接影响，更不能比较 ATE。

`a_bright_solution_diag_full_r05` 的 651 帧、3,255 条迭代记录均按 `p_after` 与
`pre.tum` 成功匹配时间，无 JSON 损坏。点面传播位置到后验位置的更新
P50/P90/P95/P99/max 为 0.513/1.368/1.777/2.699/3.785 cm；6×6 位姿块条件数
P50/P90/P99/max 约 485/806/1121/1397，最小特征值始终为正（全段最小约 3942）。
所有扫描均执行 5 次迭代，最大更新多出现在第一次迭代，随后通常收敛。
因此目前**不支持“H 秩缺失导致任意沿墙滑动”**，但也没有排除错误点面对应、
地图变化、IMU 传播与 LiDAR 观测不一致或真实快速运动。原始 IMU 在 16–17 s 有
约 `-0.116 g` 的机体 x 向平均加速度和最大约 0.48 rad/s 角速度，不能只凭帧间位移
或速度估计判定该段必然发散。

各次完整轨迹路径约 22.3–23.9 m、最大相邻步长约 10–21 cm，跨回放差异明显；没有独立
真值，不能宣称绝对 ATE。`VALID + POST_SIGINT_SEGV_SEE_LOG` 表示已知收尾段错误，
上述 PCD 均已完成 header、点数和 payload 校验，但不是“所有节点干净退出”。

本轮没有进行 LIO 参数修复，也没有把配准位移应用到 PCD。下一步若继续，应优先在
**同一可复用轨迹/扫描序列**上核查异常时段的点面对应与地图平面稳定性，并将原图、
IMU 传播和逐扫描时间对齐；在获得可重复的同轨迹基线前，不扩大颜色、KNN、补洞、
去重、全局时间偏移或视觉权重扫描。

## 11. 单体四路在线产品与轨迹一致性（2026-12-16）

本节是 `visual_a_app + 第三方 Super-LIO` 的结果，**不是 §10 的 FL2 split A**。
复现入口为 [`super_livo_visual_a/scripts/run_four_products.sh`](super_livo_visual_a/scripts/run_four_products.sh)，
公共输出配置为 [`config/four_products_common.yaml`](super_livo_visual_a/config/four_products_common.yaml)。

```bash
A=solution_a_lightweight/super_livo_visual_a

# Bright：完整 66.7 s，START=0，0.5x，1280x1024 标定
SEQ=bright MODE=eskf_inject TAG=bright_v1 bash "$A/scripts/run_four_products.sh"

# Retail：默认 START=0、136 s、1x；可用 BAG/OUT_ROOT 覆盖
SEQ=retail MODE=vio_color TAG=retail_v1 bash "$A/scripts/run_four_products.sh"
```

`MODE` 可选 `lio`、`lio_color`、`vio_color`、`eskf_inject`，缺省为 `eskf_inject`。
四种模式串行执行；脚本拒绝同一 `ROS_DOMAIN_ID` 上的活动节点或 bag，不终止其他代理。
`MAP_SAVE=1` 时检查 `/map_save` 响应；`lio.map.save_interval=1` 让短序列也有可合并的
未滤波扫描分片。彩色与无色点云按**两个独立 PCD** 交付（`*_colored.pcd`、
`*_uncolored.pcd`），不拼接、不采样、不去重；需要同一场景的联合视图时，评估脚本
用 `a.pcd+b.pcd` 在内存中并联，不落盘生成合并文件（见 §11.3）。

### 11.1 位姿链与产品语义

```text
raw LIO pose_cache ──视觉修正历史 Δ(t)──► own_poses（02/03 在线融合轨迹）
                                              │
                    ┌─────────────────────────┼─────────────────────────┐
                    ▼                         ▼                         ▼
          Colorizer 点云 world 变换   colored/uncolored 地图累积    曝光时刻相机
```

- `color.geometry_use_own_odom=true`：上述三处统一使用 `snap.own_poses`；
  `color.use_own_odom` 仍可单独控制相机是否使用 own 轨迹。
- `updateColorOwnPoseBack` 按曝光 stamp 插入/替换节点；接受和拒绝的视觉帧都发布
  `T_wl_out`，避免把新矩阵写进旧 raw LIO 时间戳样本。
- `visual.require_exact_exposure_pose=true`：图像排队等待 `last_odom_stamp` 覆盖曝光
  时刻，`poseAtFromCache(..., clamp_future=false)`；0.25 s 内仍无真实覆盖则本帧视觉
  更新失败。该限制不作用于 `sync_worker_active` 的精确同步宿主位姿。
- 03 的 `color.use_factor_pose=true` 只改变相机投影节点；几何仍由
  `geometry_use_own_odom` 决定。不能把“factor 相机”误当成几何轨迹开关。
- 04 使用 staged 同步提交：视觉候选、策略允许和 ESKF 实际应用分别记录在
  `injection_trace.csv`；只有 `applied=1` 才计入实际回灌。

### 11.2 已完成结果

| 数据集 | 01 XYZI | 02 RGB | 03 RGB | 04 RGB | 04 applied |
| --- | ---: | ---: | ---: | ---: | ---: |
| Retail_Street v4 | 28,920,701 | 28,791,882 | 28,416,973 | 28,756,095 | 422 |
| Bright_Screen_Wall | 14,943,425 | 14,871,629 | 14,811,965 | 14,961,010 | 153 |

02/03 的 sweep 世界位姿与融合轨迹插值差在 Retail 中位约 2.84/2.85 mm，在 Bright 约
0.41/0.37 mm。该差值主要来自 raw odom 与曝光节点的时间插值/缓存采样，不是逐点 ID
误差。所有 PCD 均通过完整 payload、有限 XYZ 和非全黑 RGB 检查；没有体素降采样、
空间合并、跨帧去重或中位色替换。

Bright 4 mm 墙面文字覆盖率为 0.9886/0.9876/0.9884，strong-edge fraction 为
0.7128/0.7350/0.7660（02/03/04）。覆盖率近似相同，因此 edge 可作同口径比较；但没有
独立真值，不能据此声称绝对 ATE 或证明 VIO 修正必然正确。特征空间分布和 Jacobian
可观性仍需独立评估。完整证据见 `experiments/exp_records.md` §55–§59。

### 11.3 两文件点云交付（2026-12-17）

节点原生落盘 `super_livo_visual_a_colored.pcd` 与
`super_livo_visual_a_uncolored.pcd` 两个文件。交付不再把它们拼成一个
`full_rgb.pcd`，也不生成 `full_rgba.pcd` 检查视图：

- 每个文件独立校验 XYZRGB 16 字节布局、有限 XYZ、`POINTS×16 + header` 与文件字节数
  精确相等，并记录 sha256；
- 账务以 `archived_colored + archived_uncolored + archived_highlighted` 与 PCD 点数闭环，
  `not_archived` 必须为 0；
- 需要联合视图的诊断脚本（墙面渲染、跨视角自一致性）用 `a.pcd+b.pcd` 在内存并集，
  不产生合并文件；
- 无体素降采样、空间去重、跨帧去重或空洞填补。

完整 Bright/Retail 重跑证据（Bright 14,925,927 点、Retail 29,041,315 点，两者账务
全平衡）见 `experiments/exp_records.md` §63。
