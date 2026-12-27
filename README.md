# Super-LIVO

[![ROS2 Humble](https://img.shields.io/badge/ROS2-Humble-blue.svg)](https://docs.ros.org/en/humble/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

基于 ROS2 Humble 的 LiDAR–视觉–惯性里程计（LIVO）研究仓库：以 [Super-LIO](https://github.com/ypat999/Super-LIO) 为定位主干，
外挂两条视觉纠正支路（**A 轻量 / B 紧耦合**），官方 FAST-LIVO2 作为"同问题、不同解法"的对照系。

核心问题只有一个：**当 LiDAR 几何约束退化（长走廊、无特征空间）时，视觉约束能不能、以及以多大算力代价把位姿拉回来。**

- 主干不改滤波器结构与地图结构：视觉以观测形式注入 Super-LIO 的 ESIKF
  （A 走退化门控 + 状态回灌，B 走统一 ESIKF + MSCKF 多帧约束 + 跨代绝对锚点）。
- 退化度量不自造：两条支路都只消费 Super-LIO 的退化签名（`/lio/degeneracy` 或进程内快照）。
- 附带与定位解耦的彩色点云组件，用于外参精度与同步质量的目视核验。

**硬件**：Livox Avia / Mid-360 + 全局快门相机 + 集成 IMU；实机 RK3588S（A76 大核 4–7）。
**评测数据**：NTU VIRAL `eee_03`、RTK-SLAM Dataset（全站仪 <1 cm 真值）、HKU Retail_Street、自采 bag。

> **当前状态（2026-12-16）**：方案 A 的在线 LIVO 彩色地图默认采用 **staged ESKF 位姿回灌**；
> `01` 纯 LIO、`02/03` 本地 LIO+VIO reinject、`04` ESKF 实际回灌四种产品均可串行重跑。
> 点云几何、Colorizer 和相机投影必须使用同一在线轨迹，曝光时刻禁止 clamp 到旧 LIO 位姿。
> Retail 与 Bright 的完整结果见 [§A 四路在线 LIVO 产品](#a-四路在线-livo-产品2026-12-16)。
> 方案 C 的新增调参、因子注入和回放实验仍暂停，既有代码、数据与回归记录保留。

## 特性

- **两套视觉方案 + 官方对照，统一单进程部署**：`visual_a_app` / `visual_b_app` 各自一个进程、一个
  ROS 节点内同时跑 LIO 主干与视觉支路，LIO→视觉走进程内钩子，无 DDS 回环。
- **退化对抗有重复实验支撑**（NTU 走廊裁剪 ×8 次单跑）：方案 B 8/8 次不劣于同 bag LIO，
  终点误差跨跑散布从 LIO 的 55× 压到 15×（均值 −73% / 中位数 −50%）。
- **完整相机-雷达外参标定链路**：标定板（FAST-Calib-ROS2，自有 fork）与无目标
  （direct_visual_lidar_calibration）两条路线；本机外参四孔重投影 1.00/1.62 px。
- **可复现的评测与测速工具链**：官方协议 ATE、三层点云偏差、四臂统一跑批与 RK3588 绑核测速。
- 结论与踩坑全部记录在 [experiments/](experiments/README.md) 与 [docs/](docs/)。

## 仓库结构

```
Super-LIVO/
├── common/super_livo_common/      # A/B 共用纯算法头文件库（退化签名、先验、标定 loader、计时）
├── pointcloud_colorizer/          # 彩色点云独立包（A/B 共用，与定位解耦）
├── solution_a_lightweight/        # 方案 A：轻量后处理
│   └── super_livo_visual_a/       #   可执行 visual_a_app + ROS 无关 VisualPipeline
├── solution_b/                    # 方案 B（统一实现：B-Lite 主干 + 吸收旧 B 模块）
│   └── super_livo_visual_b/       #   可执行 visual_b_app + 持久锚点 + 光度 holdout ESKF + 旋转细化 + 在线多视角着色
├── solution_c_high_precision_vio/ # 方案 C：独立单目直接法 VIO（只吃相机+IMU，可单独运行）
│   └── super_livo_visual_c/       #   固定窗光度 BA + IMU 预积分；暂未并入 LIVO 主链路
├── third_party/                   # 子模块：Super-LIO 主干、FAST-LIVO2 对照、标定工具等
├── config/                        # 数据集无关的配置与相机内参
├── common/super_livo_common/config/  # LIO 主干参数（livox_360 / lio_move 等）
├── experiments/                   # 实验记录、四臂跑批、消融与历史脚本
├── tools/                         # 评测、探针、跑批守卫脚本
├── docs/                          # 设计与专项审计文档
├── freqcmd.txt                    # 常用命令清单（编译/启动/部署/跑批）
└── README.md
```

## 环境依赖

- Ubuntu 22.04 + ROS 2 Humble（x86 开发机与 RK3588S 实机同一套构建流程）
- Eigen3、PCL、OpenCV、Boost、glog、gflags、yaml-cpp
- 可选：`livox_ros_driver2` 消息包（跑官方 FAST-LIVO2 对照臂需要）

完整的一次性部署（apt 列表、子模块、DDS 环境、WSL 专用坑、标定文件落位）见
[freqcmd.txt §B](freqcmd.txt)。

## 构建

```bash
# 1. 系统依赖
sudo apt install -y ros-humble-desktop ros-humble-cv-bridge ros-humble-image-transport \
  ros-humble-pcl-ros ros-humble-tf2-ros libeigen3-dev libpcl-dev libopencv-dev \
  libboost-all-dev libgoogle-glog-dev libgflags-dev libyaml-cpp-dev

# 2. 递归克隆（依赖以 submodule 固定在 third_party/ 下）
git clone --recursive https://github.com/ypat999/Super-LIVO.git
cd Super-LIVO

# 3. 构建 LIO 核（super_lio 既是纯 LIO 基线，也是对下游暴露的库）
source /opt/ros/humble/setup.bash
(cd third_party/Super-LIO && \
  colcon build --packages-select super_lio --cmake-args -DCMAKE_BUILD_TYPE=Release)

# 4. 构建公共库、着色组件与 A/B 两套方案
source third_party/Super-LIO/install/setup.bash
colcon build --packages-select super_livo_common pointcloud_colorizer \
  super_livo_visual_a super_livo_visual_b --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- **必须 Release 构建**：Debug 下着色耗时从 4~5 ms 劣化到几十 ms。
- `direct_visual_lidar_calibration` 自带子模块，需 `git submodule update --init --recursive` 后才能编译。

## 快速开始

```bash
source /opt/ros/humble/setup.bash
source third_party/Super-LIO/install/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=93

# 纯 LIO 基线
ros2 run super_lio super_lio_node --ros-args \
  --params-file common/super_livo_common/config/livox_360.yaml
ros2 bag play <bag> --rate 1.0

# 方案 A（默认 visual-debug + 视觉更新 + staged ESKF 回灌）
ros2 run super_livo_visual_a visual_a_app --ros-args \
  --params-file third_party/Super-LIO/src/super_lio/config/r3live.yaml \
  --params-file solution_a_lightweight/super_livo_visual_a/config/visual_a_params.yaml

# 纯 LIO/只染色对照必须显式关闭视觉更新与注入
#   -p super_livo_visual.update.enable:=false
#   -p super_livo_visual.inject:=false

# 方案 B（统一实现：LIO 主干 + 视觉支路同进程；默认启用 geom_minobs4 最优组合，
# 仅记录不写回时改用独立 override 设置 visual_lite.mode: "shadow"）
ros2 run super_livo_visual_b visual_b_app --ros-args \
  --params-file common/super_livo_common/config/lio_move.yaml \
  --params-file solution_b/super_livo_visual_b/config/visual_lite_ntu_eee03.yaml
```

- 退出用 `SIGINT`（Ctrl-C）：两臂都走 `shutdownAndSave()` 同步落盘，`kill -9` 会丢最后的彩色地图。
- 推荐用统一跑批（含互斥、残留清理、产物归集，禁止并行）：

```bash
OUTROOT=/home/ywj/slam_data/paper_$(date +%Y%m%d) RATE=1.0 \
  bash experiments/scripts/paper_matrix/run_one.sh test4 a
# seq: ntu01 ntu03 rtk retail move test4 room    arm: fl2 a b sl
```

更多命令（bag 回放、绑核、探针、清理）见 [freqcmd.txt](freqcmd.txt)。

### Retail_Street 一键入口与独立 VIO

```bash
# LIVO：Super-LIO 主状态/几何 + 相机着色；visual_a_app 默认 staged ESKF 回灌
# 四路完整产品请使用下一节的 run_four_products.sh。
bash tools/run_livo_retail.sh livo_retail 2.0 false  # 最后一个参数 false 仅用于该旧入口的显式对照

# 纯 VIO（方案 C）：不启动 LIO、不读点云，输出 TUM + 半稀疏地图点
bash tools/run_vio_c_retail.sh vio_c_retail
```

当前 Retail_Street 上纯 LIO APE≈0.02 m，而独立 C 的 APE≈4.87 m（Sim3），
因此 C 暂不注入 LIVO；两者是相互独立的运行入口，边界与实测依据见
[solution_c_high_precision_vio/README.md](solution_c_high_precision_vio/README.md#与-livo-的边界2026-12-04)。
不加回环。**2026-12-14 起暂停 C 的新增调参、因子注入和回放实验**；这不是删除或回退 C，
已有机制、测试和实验记录继续保留。

### 2026-12-14：C 暂停与彩色点云阶段结论

#### 已完成的过程

1. **标定与坐标链核查**：RGB、bag camera pinhole 和 ROS 参数中的 Retail 相机内参/畸变一致；
   FL2 的 `Rcl/Pcl` 与 RGB 节点一致。早期 exporter 读到的旧 `T_il` 默认值会在首帧被真实
   FL2 外参纠正，本轮使用 `T_il=(0.04165, 0.02326, -0.0284)`。配置一致不等于物理标定无误差。
2. **输出语义核查**：确认 2 cm 体素会合并重复观测；当前诊断输出统一 `voxel=0`，不做体素
   降采样、空间去重或跨帧重复点删除。LIO 定位/配准内部的 feature-surf/voxel-map 滤波不属于
   PCD 输出后处理，二者单独区分。
3. **时序与 run 间差异排查**：观察并记录过 IMU loopback、C queue-drop、图像/ dense cloud 迟到
   和不同 run 的轨迹分叉。可靠图像订阅、队列与时间窗调整只用于诊断；没有放宽视觉匹配、内点、
   深度质量或 `max_factor_age_s`。
4. **原生 VIO 染色对照**：外部 RGB 消费端与原生 `publish_frame_world()` 的 VIO 后位姿投影/append
   保存链路存在明显结果差异。原生 internal 完整 run 输出 18,904,148 点，对官方 v2 的同口径
   NN p50/p90 为 6.30/21.04 mm、RGB MAE 15.21，优于此前外部链路。
5. **C 后位姿接入同公式染色**：在独立 RGB 消费端增加 native-world 模式，以图像时刻的 C 后
   `T_wi` 投影，但保留扫描原有世界 XYZ；dense body 点先用该扫描的 LIO 位姿和 `T_il` 还原。
   增加图像切帧/host 时间匹配、最多 2 s 位姿等待和实际染色位姿 trace，并用合成测试验证
   “投影使用新位姿、输出 XYZ 不变”。

#### 最新完整 C/C-off 结果

两组均为完整 bag、0.5× 回放、CPU 0–11、dense body、`voxel=0`、关闭最大深度门限、
`color_crop_ratio=1.0`、3 px 像素边界和相同相机/外参。对官方 v2（18,893,454 点）统一均匀
抽取 600,000 点；NN 统计全部查询点，RGB MAE 只统计 NN 距离 `<20 mm` 且双方非黑的近邻。

| 候选 | PCD 点数 | NN p50 | NN p90 | d<10 mm | RGB MAE | >30% |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| C 后图像时刻位姿染色 | 17,156,901 | 13.35 mm | 63.72 mm | 43.2% | 19.12 | 17.56% |
| C-off 同公式染色 | 16,862,737 | 24.05 mm | 103.70 mm | 31.6% | 19.28 | 17.73% |
| 原生 internal | 18,904,148 | 6.30 mm | 21.04 mm | 71.5% | 15.21 | 12.20% |
| 外部 `NATIVE_relax100d` | 18,407,921 | 30.17 mm | 55.77 mm | 16.4% | 20.88 | 19.79% |

C 组 exporter 发布 1082 条，host factor trace 为 **applied 819 / stale 14**；applied 单次
位置修正中位 5.766 mm、p90 11.701 mm、最大 32.113 mm，旋转修正中位 0.0007586 rad。
实际染色位姿 trace 中 C/C-off 分别为 1224/1233 行，全部匹配 `frameImageCutTime`，最大时间差约
0.00012 ms，两组均只有末尾一帧 `no_pose=1`。C 的 `image_state` 与 `post_visual` 在 1291 个
同时间戳帧上全部一致，证明有效染色帧使用的是 **C 更新后的图像时刻状态**。

两份 C/C-off PCD 均通过 payload 长度、xyz 有限性和 RGB 非黑独立校验，且 `saved=projected`。
两组均在轨迹和 PCD 保存完成后收到 SIGINT，关闭阶段出现一次段错误；这不影响已落盘并校验的
PCD，但不能记为干净退出。

#### 为什么暂停以及结论边界

- C 组该次 run 的全图 NN 指标好于 C-off，但 RGB MAE 仅从 19.28 到 19.12，且仍明显落后原生
  internal；不足以支持继续靠调参宣称问题已解决。
- C-off 与 C 的同时间戳轨迹差中位 **36.0 mm**、p95 81.3 mm、最大 98.7 mm；C 与原生 internal
  的中位差 **79.7 mm**。这些是不同运行轨迹的**相对差异，不是 ATE**。
- 各组扫描、有效图像帧、dense/fallback 比例和最终点数不同；对官方 v2 的 NN/颜色指标同时混入
  轨迹、几何和覆盖差异，不能全部归因于 C 位姿或染色公式。
- 当前 C 对照的 `vio_update_en=false`，fl2 LIO 不初始化原生 VIO。本轮是**独立 RGB 消费端复刻
  原生主要投影数学**，不是把 C 直接合并进 `LIVMapper::publish_frame_world()` 的完全体；图像队列、
  点筛选、逐点时间、颜色更新和保存语义尚未证明逐行等价。
- Retail_Street 没有可靠真值，官方 v2 也是另一次运行的参考结果。因此不报告绝对精度或精度提升，
  也不据此给出 C 与原生的精度排名。

暂停期间保留 C 的独立 VIO、米制前端、exporter、测试和既有结论，不删除代码。若后续恢复，
优先做“**同一批世界点、同一幅图像、同一时间戳，只替换投影位姿**”的离线重投影，并先核查
`/cloud_registered_body` 的坐标系、逐点去畸变/时间语义和原生 append 条件；在共同帧/共同覆盖
下分离轨迹差与染色差。

完整自包含交接（含公式、参数、统计口径和待专家判断的问题）见
[EXPERT_HANDOFF_20261213.md](EXPERT_HANDOFF_20261213.md)。

## A：四路在线 LIVO 产品（2026-12-16）

统一入口：

```bash
A=solution_a_lightweight/super_livo_visual_a
TAG=my_run SEQ=bright MODE=eskf_inject \
  bash "$A/scripts/run_four_products.sh"

# 其他模式：lio / lio_color / vio_color / eskf_inject
# 默认 MODE=eskf_inject；OUT_ROOT 可覆盖输出根目录。
```

`SEQ=bright` 使用 `Bright_Screen_Wall`、START=0、DURATION=67、RATE=0.5；
`SEQ=retail` 默认使用修复 point offset 后的 Retail bag、START=0、DURATION=136、
RATE=1。`DOMAIN` 默认 230，同一域有节点或 bag 播放时脚本拒绝启动，不会终止其他
代理进程。脚本串行执行并保存参数、二进制 SHA-256、TUM、pose/injection trace 和
完整 PCD；`lio.map.save_interval=1` 保证短序列 `/map_save` 也有未滤波分片可合并。

| 产品 | 几何与颜色来源 |
| --- | --- |
| `01_pure_lio_xyzi.pcd` | 纯 LIO dense XYZI；视觉更新与注入关闭 |
| `02_lio_vio_fused_rgb.pcd` | 在线 `reinject` LIO+VIO 修正轨迹同时用于点云世界变换、地图累积和曝光取色 |
| `03_vio_optimized_pose_rgb.pcd` | 与 02 同一在线融合几何；相机投影使用每帧精确 factor 曝光位姿，不写 ESKF |
| `04_vio_eskf_injected_rgb.pcd` | staged 位姿观测实际写入 ESKF 后生成的轨迹、dense 几何与颜色；默认方式 |

关键约束：

- `color.geometry_use_own_odom=true` 让 02/03 的 Colorizer、彩色/未染色/高光地图
  累积都使用 `own_poses`，不再出现“raw LIO 几何配 VIO 相机”的系统性错位。
- `visual.require_exact_exposure_pose=true` 等待真实 LIO 覆盖曝光时刻；超时无覆盖
  则跳过该次视觉更新，不把约 100 ms 前的旧 LIO 样本伪装成当前曝光位姿。
- `color.use_factor_pose` 只选择相机投影节点，不能替代几何轨迹选择。
- 彩色交付由 colored + uncolored 直接顺序拼接；`split.rgb_voxel_size=0`，
  不做体素降采样、空间合并、去重、中位色替换或空洞填充。灰色 `(128,128,128)`
  是保留的未染色点。

最近两次完整运行：

| 数据集 | 01 点数 | 02 点数 | 03 点数 | 04 点数 / ESKF applied |
| --- | ---: | ---: | ---: | ---: |
| Retail_Street v4 | 28,920,701 | 28,791,882 | 28,416,973 | 28,756,095 / 422 |
| Bright_Screen_Wall | 14,943,425 | 14,871,629 | 14,811,965 | 14,961,010 / 153 |

所有正式 PCD 均通过 declared/read、16 字节 payload、有限 XYZ 和 RGB 检查。
Bright 4 mm 墙面文字覆盖率三组均约 0.988，strong-edge fraction 为
0.7128 / 0.7350 / 0.7660（02/03/04）。这是同口径图像一致性指标，不是独立真值
ATE；不同运行的点集和队列负载不同，也不能把全部差异归因于某一个参数。
详细运行目录、SHA-256、门限和局限见 [experiments/exp_records.md §55–§59](experiments/exp_records.md)。

## 参数文件规范（ROS 2 params YAML）

仓库内所有 params YAML（A/B 支路配置、LIO 主干配置、跑批用的合并文件）统一为同一种格式：
**顶层只允许 `/**` 通配 + `ros__parameters`，禁止在顶层写死节点名**。

```yaml
/**:
  ros__parameters:
    lio.ros.lidar_topic: "/livox/lidar"     # ① 原版 Super-LIO 主干段：扁平 lio.* 名字，与上游一字不动
    super_livo_visual:                       # ② 视觉支路段（A / B 共用同一套名字，同类已合并）
      cam_width: 1280
      Rcl: [-0.0171, -0.9998, -0.0064, ...]
      gate.max_reprojection_rmse: 6.0
      pcd.save_dir: "/home/ywj/slam_data/output/move_a"
```

- **摊平机制**：rcl 把 `ros__parameters:` 下的嵌套 map 摊平成点号参数名，落到参数服务上的真实名字是
  `super_livo_visual.cam_width`、`super_livo_visual.pcd.save_dir`。代码侧读取必须带此前缀：
  A 侧 `vp("name")` helper、B 侧 `kVisualParamPrefix`。
  **文档里写分支内短名，命令行 `-p` 覆盖必须写全名**（`-p super_livo_visual.pcd.save_dir:=…`）。
- **同一份文件可直接喂官方 `super_lio_node` 跑纯 LIO**：主干不认识 `super_livo_visual` 分支，
  对未声明的 override 静默忽略，不必维护两份配置。
- **标定源覆盖（最高优先级）**：分支内 `calib.camera_intrinsic_yaml` / `calib.fast_calib_result`
  给出路径且读取成功时，用 `config/camera_intrinsic.yaml` 的内参+畸变与 FAST-Calib 的外参
  覆盖本文件的 `cam_*` / `Rcl` / `Pcl`；路径为空或读取失败则沿用数据集 yaml。
  loader 在 `common/super_livo_common/include/super_livo_common/calibration_source.hpp`。

### A/B 同类参数的合并改名

方案 B 旧名（`lv.*` / `app.*` / `est.enable_visual`）中与 A 语义相同的一律并入 A 的命名族：

| B 旧名 | 新名（分支内短名） | 说明 |
| --- | --- | --- |
| `lv.huber_delta` / `sigma_pix` / `sigma_anchor` / `min_constraints` / `max_pixel_error` / `max_pixel_error_anchored` | `reproj.*` 同名 | 与 A 的 `reproj.*` 合并 |
| `lv.pixel_radius` | `depth.pixel_radius` | 同一概念（都喂 `associationVariance`） |
| `lv.anchor_keep_sec` | `depth.anchor_keep_sec` | — |
| `lv.prior_*`（pos/rot/vel，含 healthy/degen） | `update.prior_*` | 与 A 的 `update.prior_*` 合并 |
| `lv.prior_directional_en` | `update.directional_prior_en` | — |
| `est.enable_visual` | `update.enable` | 与 A 同义 |
| `app.embed_visual` / `app.visual_inject` / `app.visual_inject_max_dt` | `embed` / `inject` / `inject_max_dt` | 挂在 `super_livo_visual` 分支根下 |

刻意**不合并**的三组（机制不同，强行合并会改行为）：A 的 `gate.*`、B 的
`est.visual_info_ratio(_degen)`、B 的 `guard.*`。

| 归属 | 参数族 |
| --- | --- |
| A 独有 | `gate.*`、`klt.*`、`evo.*`、`image_save.*`、`calib.*` |
| B 独有 | `est.*`、`msckf.*`、`photo.*`、`rot_refine.*`、`scheduler.*`、`lifecycle.*`、`kf.*`、`guard.*`、`patch.*`、`e2.*` |
| A/B 同名 | `cam_*`、`Rcl`、`Pcl`、`scale`、`image_topic`、`imu_topic`、`align.*`、`color.*`、`pcd.*`、`image.qos_reliable` |

> `experiments/config/livox_360_visa*.yaml` 里的 `lio.visual.*` 是上游 Super-LIO 自带视觉的参数，
> 属于 ① 主干段，不参与合并、不改名。

统一过程与验收见 [exp_records §40](experiments/exp_records.md)。

## 方案与目录

设计说明见 [docs/monolith_refactor.md](docs/monolith_refactor.md)（单体化设计与实施）与
[experiments/gpt双方案设计.md](experiments/gpt双方案设计.md)（最初的双方案设计）。

| 目录 | 方案 | 内容 |
| --- | --- | --- |
| [solution_a_lightweight](solution_a_lightweight/README.md) | A：极致轻量化 | Super-LIO + FAST/PyrLK + 2D-3D 重投影 + 退化门控 + 状态回灌（`update.reinject`） |
| `solution_b` | B：统一实现 | B-Lite 主干（ESKF 后置外部观测 + 光度 holdout + 全量 dense 彩色 PCD）+ 吸收旧 B 的持久锚点/失配状态机、旋转估计与滑窗细化、在线多视角着色、KLT LSSD/补点 |
| [pointcloud_colorizer](pointcloud_colorizer/README.md) | 共用组件 | 彩色点云独立包（逐点运动补偿 + 遮挡剔除 + 1 cm 体素时间中位抗椒盐） |
| [common/super_livo_common](common/super_livo_common/README.md) | 共用组件 | 退化签名映射、各向异性先验、测量方差、标定 loader、延时计时 |

> 2026-12-19 B 独立重构（A 目录保持冻结）：`solution_b/super_livo_visual_b/include/super_livo_visual_b/runtime/`
> 新增 B 专用运行层模块：`bounded_queue`（有界任务队列）、`exposure_pose_buffer`（曝光时刻位姿 SO3 插值/端点贴齐/间隔拒绝）、
> `visual_commit_policy`（基于同源 LiDAR 信息矩阵特征值的健康/退化自适应位姿修正上限）与 `color_worker`
> （dense 着色单消费者 FIFO，不丢帧）。`visual_update` 增加 `max_pose_translation_delta_m` /
> `max_pose_rotation_delta_deg` 位姿变化量回滚守卫；默认关闭以保持既有基线行为。
>
> 2026-12-19 配置矩阵与最优组合（NTU VIRAL eee_03 全 bag，GT 覆盖段 151 s，182 s 回放，
> 统一 `visual_lite.mode=enabled`、全量 dense body/world 输出、`rgb_voxel_size=0`）：
>
> | 配置 | ATE RMSE | 中位 | P95 | RPE 10 s | RPE 30 s | 视觉 applied | 耗时 |
> | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
> | pure_lio（仅参考） | 0.129550 | 0.119532 | 0.195947 | 0.185274 | 0.179737 | 0 | 82 s |
> | baseline_enabled（默认 photo） | 0.147 | 0.132 | 0.253 | 0.217 | 0.207 | 1592 | 311 s |
> | anchor_only | 0.154 | 0.133 | 0.269 | 0.230 | 0.222 | 1609 | 350 s |
> | commit_tight（0.02 m/0.5°） | 0.146 | 0.129 | 0.253 | 0.218 | 0.207 | 1603 | 349 s |
> | photo_gated_default / 12% / 3% | 0.145 / 0.134 / 0.130 | — | — | 0.214 / 0.194 / 0.187 | 0.204 / 0.187 / 0.181 | 仅退化帧 | 385–396 s |
> | photometric_downweight（σ_gray=10，12 patch） | 0.129721 | 0.1196 | 0.1964 | 0.185155 | 0.179877 | 1630 | 322 s |
> | geom_only / geom_stride2 / geom_anchor | 0.130 / 0.130 / 0.134 | — | — | 0.185 / 0.186 / 0.192 | 0.180 / 0.181 / 0.187 | — | 90–113 s |
> | **geom_minobs4（最优默认）** | **0.129517** | **0.119184** | 0.196528 | **0.184939** | **0.179584** | **1235** | **77–96 s** |
>
> 结论：默认光度量测权重会让视觉修正持续引入偏差，把 ATE 从 0.130 m 拉到 0.147 m；
> 将光度降权（σ_gray=10、12 patch）可恢复至 0.1297 m，几何视觉更新（`min_observations=4`）
> 最优 0.1295 m 且耗时降至约 1/3，因此 `visual_lite_ntu_eee03.yaml` 默认采用
> `photometric_enabled=false` + `min_observations=4` + `mode=enabled`；`photo_gated*` 说明
> 按 LiDAR 信息矩阵只对退化帧开光度也只能接近而不能超过几何组合；`photometric_downweight`
> 保留为需要光度约束时的备选。`async_color` 默认 `false`（修复阻塞入队未唤醒消费者导致
> 离线 drain 超时的缺陷后，已在 12 s smoke 验证异步着色 rc=0；默认保持同步确定性离线落盘）。
> 最终验证产出：`/home/ywj/slam_data/output/solution_b_refactor_20261219/final_geom_minobs4/`
> （`lio.tum`、`eval.json`、19,374,018 点全量 `lio_dense_world.pcd`、`recording_complete.json`
> 且 `pcd_voxel_downsample=false` / `spatial_dedup=false`）。A 方案目录本轮未改动。

### 公共库与独立可执行

`third_party/Super-LIO` 的 `super_lio` 只作为**公共代码库**被引用
（`find_package(super_lio REQUIRED)` + `super_lio::lio`）：

| 可执行 | 所属 | 内容 |
| --- | --- | --- |
| `super_lio_node` | `third_party/Super-LIO` | 纯 LIO 基线，不含任何视觉代码 |
| `visual_a_app` | `solution_a_lightweight` | 单进程：Super-LIO 主干 + 方案 A 视觉支路 |
| `visual_b_app` | `solution_b` | 单进程：Super-LIO 主干 + 方案 B 视觉支路（后置观测写回 ESKF） |

`super_lio` 对下游只暴露两个与视觉无关的扩展点，默认路径逐位不变：

- `virtual void ExternalObserve()`：每帧 LiDAR 更新之后、建图与输出之前的空钩子；
- `ESKF::UpdateObserveFull(H, r, R)`：任意维观测更新（H 列序为 18 维误差状态）。

## 子模块（third_party）

```bash
git clone --recursive https://github.com/ypat999/Super-LIVO.git
# 已克隆过：
git submodule update --init --recursive
```

| 路径 | 上游仓库 | 分支 | 固定提交 |
| --- | --- | --- | --- |
| `third_party/FAST-LIVO2-ROS2` | https://github.com/ypat999/FAST-LIVO2-ROS2.git（fork 自 U-AMC/FAST-LIVO2-ROS2） | main | `cc47106` |
| `third_party/Super-LIO` | https://github.com/ypat999/Super-LIO.git | ros2 → no-de-check → exp/degeneracy-adaptive | `326ed21`（工作区检出 `67c0acd`） |
| `third_party/basalt` | https://github.com/VladyslavUsenko/basalt.git | master | `0f3b2b5` |
| `third_party/rpg_svo_pro_open` | https://github.com/uzh-rpg/rpg_svo_pro_open.git | master | `ca371f3` |
| `third_party/direct_visual_lidar_calibration` | https://github.com/koide3/direct_visual_lidar_calibration.git | main | `02a0dc0` |
| `third_party/FAST-Calib-ROS2` | https://github.com/ypat999/FAST-Calib-ROS2.git（fork 自 MaroSalah02/FAST-Calib-ROS2） | main | `8963f32` |

Super-LIO 与 FAST-LIVO2-ROS2 为自有 fork：

- Super-LIO 的实验改动在 `no-de-check` / `exp/degeneracy-adaptive` 分支（beam_err/dept_err
  距离自适应方差、K=8 拟合邻域、平面残差软降权等），另加了与视觉无关的
  `onLioOutput` / `onDenseCloud` 钩子与 `degeneracySnapshot()`。
- FAST-LIVO2-ROS2 在上游 `a09599a` 之上有三批改动：
  ① `ae28b0c` 修三处功能缺陷（`blind_sqr` 分支未赋值、MID360 话题订阅缺失、odom 时间戳改用
  lidar 帧时刻）；② `b9f931f` 加滚动淘汰视觉地图点（`pruneVisualMap`），解决长序列 OOM；
  ③ `cc47106` 加图像入 VIO 前去畸变（`camera.undistort_en` / `camera.dist_coeffs`）。

## 相机-雷达外参标定

两个标定子模块，分别对应"标定板"与"无目标"两条路线：

1. **标定板**：`FAST-Calib-ROS2` —— 四 ArUco + 四圆孔板，PnP 求外参，**不需要初值**，
   单场景即可出结果。参数在 `third_party/FAST-Calib-ROS2/config/qr_params.yaml`。
2. **无目标**：`direct_visual_lidar_calibration` —— 全自动直接视觉-雷达配准，无需标定板也无需初值。

本机相机（海康 MV-CB013，1280×1024 全局快门）的实测内参与畸变归档在
[config/camera_intrinsic.yaml](config/camera_intrinsic.yaml)；2×2 binning（640×512）
模式见 [config/move_intrinsic_640.yaml](config/move_intrinsic_640.yaml)。

手持 move 的配置已统一收敛到 `config/`，按分辨率各一套：

| 用途 | 1280×1024 全幅 | 640×512（2×2 binning） |
| --- | --- | --- |
| FAST-LIVO2 主参数 | [config/move_fl2.yaml](config/move_fl2.yaml) | 同左（与分辨率无关） |
| FL2 相机黑板（parameter_blackboard） | [config/move_camera_1280.yaml](config/move_camera_1280.yaml) | [config/move_camera_640.yaml](config/move_camera_640.yaml) |
| FAST-LIVO2 标定（内参+外参） | [config/move_calib_1280.txt](config/move_calib_1280.txt) | [config/move_calib_640.txt](config/move_calib_640.txt) |
| OpenCV 内参（A/B/C/D） | `config/camera_intrinsic.yaml` | [config/move_intrinsic_640.yaml](config/move_intrinsic_640.yaml) |

**统一标定（2026-12-15，shots02+03 联合 ML）**：内参为 2026-12-02 棋盘重标定
（RMS 0.281 px）；LiDAR→Camera 外参已写入 A/B 的 `*_move.yaml`、
`config/move_fl2.yaml` 与 `config/move_calib_1280.txt`：

```
Rcl = [-0.013742, -0.999894, 0.004880,
        0.453009, -0.010577, -0.891443,
        0.891400, -0.010040, 0.453106]
Pcl = [-0.001403, -0.091819, -0.034896]
```

远场（5–15 m）边缘距离场对多版外参不可分辨（差值 <1 px，本底 3–16 px），
故统一采用 2026-12-15 联合标定结果，以板面几何与像素重投影残差为准。
细节见 [exp_records.md](experiments/exp_records.md)。

## 评测与工具

| 工具 | 用途 |
| --- | --- |
| [experiments/scripts/paper_matrix/](experiments/scripts/paper_matrix/) | 四臂（fl2/a/b/sl）× 七序列统一跑批，产物含 odom/pcd/latency/meta |
| `tools/odom_vs_gt.py` | 官方协议 ATE（T_B_PRISM + combteeth 0.1 s + SE(3) Umeyama） |
| `tools/rtk_pcdev.py` | 三层点云偏差（L1 散布 / L2 重影 / L3 刚体偏置） |
| `tools/traj_compare.py` / `tools/odom_vs_gt.py` | 轨迹逐点对比 |
| `tools/latency_probe_cpp` | 外部端到端延迟探针（C++ generic subscription，不反序列化） |
| `tools/ros_batch_guard.sh` | 跑批互斥与残留检查 |

实验结论、对照数据、RK3588 测速方法与待办实验见 [experiments/README.md](experiments/README.md)。

## 文档索引

| 文档 | 内容 |
| --- | --- |
| [docs/monolith_refactor.md](docs/monolith_refactor.md) | A/B 单体化：目标、架构、公共库改动、分阶段实施、验证数据、踩坑 |
| [docs/HANDOVER_2026-11-08.md](docs/HANDOVER_2026-11-08.md) | 工作主线交接：染色诊断链、官方图像消融、RTK-SLAM 评测、滚动淘汰 |
| [docs/](docs/) | 专项审计：地图更新机制、OctVox、去畸变管线、点云质量指标、数据清单 |
| [experiments/README.md](experiments/README.md) | 实验总览：与 FL2 的差异、关键结论、测速方法、待办 |
| [EXPERT_HANDOFF_20261213.md](EXPERT_HANDOFF_20261213.md) | 彩色点云/C 后位姿染色的自包含专家交接：过程、数据、公式与待判断问题 |
| [experiments/exp_records.md](experiments/exp_records.md) | 主线实验日志（逐次改动的数据与结论） |
| [freqcmd.txt](freqcmd.txt) | 编译、A/B 启动、环境部署、bag 回放与清理命令 |
| [experiments/speed_test.md](experiments/speed_test.md) | RK3588 实机测速原始报告 |

## 已知注意事项

- **Release 构建**，否则着色与前端耗时不可用。
- **退出用 SIGINT**，`kill -9` 会丢最终彩色地图。
- **跑批禁止并行**：`run_one.sh` 自带 `flock` 与残留清理，绕过它手工起多个实例会因
  FastDDS 共享内存端口冲突导致 0 odom。
- **图像时钟**：`move_ros2` / `test4_move` 的图像 header 是主机时钟，必须用
  `super_livo_visual.img_time_offset` 覆盖，否则图像时间落在 2026 年。
- **WSL**：需删除 `127.0.0.1` 的 loopback 单播路由，且统一用 FastDDS（CycloneDDS 回放会掉帧）。
- **数据侧问题**：自采 2026-11 move bag 的"幽灵层"源于相机话题断流 2.62 s，只能重录，
  不要从算法层修（详见实验结论）。

## 更新日志

- **2026-12-14**：暂停 C 的新增调参、因子注入和回放实验，保留代码与历史记录；README 汇总
  Retail 彩色点云排查、原生 internal 对照和 C/C-off 同公式染色结果，明确跨 run 轨迹/覆盖
  混杂及无真值评价边界，并归档自包含专家交接稿。
- **2026-11-19**：全仓 params YAML 统一为 `/**` + `ros__parameters` + `super_livo_visual` 分支；
  A/B 完成单体化（S2），`visual_{a,b}_node` 删除，LIO→视觉全部进程内直推；
  B 修复退出落盘（`shutdownAndSave()`）。
- **2026-11**：B 前端由单层 SSD 改金字塔 LK；选轨 O(n²) 修复（单帧最坏 422 → 2.1 ms）；
  holefix 重标外参；官方 FAST-LIVO2 长序列 OOM 修复。
- 历史明细见 [experiments/exp_records.md](experiments/exp_records.md)。

## 致谢

本仓库建立并参考于以下开源工作（各子模块固定提交见上表）：

- [Super-LIO](https://github.com/ypat999/Super-LIO)：LIO 主干；
- [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2) 及 [FAST-LIVO2-ROS2](https://github.com/U-AMC/FAST-LIVO2-ROS2)：对照系统；
- [rpg_svo_pro_open](https://github.com/uzh-rpg/rpg_svo_pro_open)、[basalt](https://github.com/VladyslavUsenko/basalt)：视觉前端与特征生命周期管理参考；
- [FAST-Calib](https://github.com/xuankuzcr/FAST-Calib) 及 [FAST-Calib-ROS2](https://github.com/MaroSalah02/FAST-Calib-ROS2)：标定板外参；
- [direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration)：无目标外参；
- [velo2cam_calibration](https://github.com/beltransen/velo2cam_calibration)：标定板板型来源。

## License

本仓库代码以 [MIT License](LICENSE) 开源；`third_party/` 各子模块遵循其上游原始许可证。
