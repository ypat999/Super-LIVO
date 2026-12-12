# 方案 B：紧耦合 LiDAR-Visual-Inertial（相对稳定可靠）

> **2026-12 当前实现：单 ESKF 迭代内视觉因子。** VisualPipeline 只负责特征、锚点、关键帧和
> 重投影观测，不再运行第二估计器、速度/重力守卫或延迟地图提交。视觉 H/r 在 Super-LIO 的
> 同一次 LiDAR ESKF 迭代中累加；图像时刻源位姿与当前扫描尾位姿的相对运动固定，后续迭代
> 通过完整 6×6 变换联动。下文 §1–§5 已按当前链路更新；§9 保留为历史实验记录，其中关于
> `b_own`、独立先验/速度守卫、UnifiedEstimator 和旧二次更新的数字不适用于当前版本。
>
> 复现入口：`experiments/scripts/paper_matrix/run_b_isolated.sh`（支持 CPU 亲和性、
> 独立 ROS_DOMAIN_ID、SMOKE、INJECT、DEBUG、RECORD）。轨迹汇总：
> `python3 experiments/scripts/paper_matrix/b_traj_report.py <run_dir>`。
> B 与 C++20 的 Super-LIO 链接，独立构建时也必须使用 C++20。

> 历史状态：**已实现并接入 ROS2 节点**（统一 ESIKF、测量噪声模型与信息量上限已补齐，估计器修过 IMU 初始化），已在 NTU VIRAL `eee_03` 做过早期评测（ATE 0.681 m，IMU 初始化修复后未重测，见 `docs/HANDOVER_2026-11-08.md`）。退化对抗实验（走廊裁剪、`Y_HALF=1.2`）已用 **8 次重复单跑**验证：B 8/8 次不劣于同 bag LIO，并把终点误差的跨跑散布从 LIO 的 14~794 m 压到 8~128 m；抑制幅度按口径为均值 −73% / 中位数 −50%（单次数字不可复现，勿引用）。机制与结论见 §9，选轨耗时修复见 §9.6。下文架构与接口约定仍然有效。

> 2026-11 更新：Patch 前端改**金字塔 LK**（§9.7）；`b_own` 速度观测 / 守卫 / 10 Hz 同频三层修复，恢复全程彩色点云（§9.8）；新增**旋转后处理通道**（默认关）与 `odom_rot_refined`（§9.9）；Retail_Street 现状态三轮跑批 66.80–66.83 m / 闭环 23–35 mm（§9.10）。

## 1. 目标与边界

- 视觉具备**独立短期运动估计能力**，再与 Super-LIO 紧耦合，而不是只做图像上色。
- 统一状态估计器：仍以 Super-LIO 的 ESIKF 为中心，不引入第二套 EKF/滑窗优化器。
- 借鉴 Basalt / SVO Pro / FAST-LIVO2 的前端与特征管理机制，不直接移植其完整后端。

## 2. 系统架构

```
MID360 + IMU ─┐
              ├─► Super-LIO（LiDAR 匹配 / OctVox 几何地图）
全局快门相机 ─┘            │
                           │ 当前位姿、几何地图
                           ▼
                 视觉前端（KLT/LSSD Patch + 特征生命周期）
                           │ 多帧特征轨迹
              ┌────────────┴────────────┐
              ▼                         ▼
   LiDAR/持久地图锚点 2D-3D 因子     MSCKF 多帧方程（当前仅质量/诊断）
              │                         │
              ▼                         └──► 视觉质量统计，不写入 ESKF
   宿主 ESKF 同迭代累加（IMU + LiDAR + Visual）
                           │
                宿主 OctVox 地图 / 位姿 / 输出
                           ▼
                   统一轨迹 + 彩色点云
```

## 3. 目录结构与模块职责

```
solution_b_tight_coupled/
├── super_livo_visual_b/
│   ├── include/super_livo_visual_b/
│   │   ├── state/state_layout.hpp              # 状态定义与块索引（R,p,v,bg,ba,g,T_IC,T_IL）
│   │   ├── frontend/patch_tracker.hpp          # PatchTracker：KLT/LSSD 图像块跟踪
│   │   ├── frontend/feature_lifecycle.hpp      # FeatureLifecycle：new/tracked/mature/lost
│   │   ├── feature_map/feature_track.hpp       # FeatureTrack：多帧观测轨迹
│   │   ├── feature_map/keyframe_manager.hpp    # 视觉关键帧与轨迹地图（独立于 OctVox）
│   │   ├── constraint/lidar_visual_constraint.hpp  # 2D-3D 重投影（地图辅助）
│   │   ├── constraint/msckf_constraint.hpp         # 多帧重投影 + 零空间投影
│   │   ├── constraint/photometric_constraint.hpp   # 可选 Patch 光度残差
│   │   ├── constraint/visual_factor.hpp            # 宿主位姿投影、Jacobian、延迟相对运动
│   │   ├── bridge/visual_factor_snapshot.hpp       # 视觉线程 → LIO 线程单槽快照
│   │   ├── estimator/rotation_estimator.hpp        # 深度辅助的相对旋转估计（非主链路）
│   │   └── estimator/rotation_refiner.hpp          # 旋转后处理（默认关，不参与定位）
│   ├── src/                                     # 与头文件一一对应的实现
│   ├── src/pipeline/visual_pipeline.cpp         # ROS 无关的视觉支路（前端+约束+着色+落盘，多线程）
│   └── src/app/visual_b_app.cpp                 # 单体入口：一个进程/一个节点内跑 Super-LIO + VisualPipeline
└── README.md
```

> 旧的 `src/node/visual_b_node.cpp` 双节点接线已在单体化（S2）中删除；LIO→视觉不再走话题。

彩色点云模块**直接复用**独立包 [`../pointcloud_colorizer`](../pointcloud_colorizer/README.md)，不做重复实现：它与定位主干解耦，两套方案共用同一份代码。

A/B 共用的纯算法（退化签名映射、各向异性先验、重投影方差模型）在
[`../common/super_livo_common`](../common/super_livo_common/README.md)；
改这些口径时**只需改一处**，两端同步生效。

## 4. 视觉约束的两类来源

| 类型 | 实现文件 | 数据来源 | 作用 |
| --- | --- | --- | --- |
| LiDAR 地图辅助 2D-3D | `lidar_visual_constraint.hpp` | OctVox 三维锚点 | 尺度/深度明确，但地图扭曲时会继承误差 |
| MSCKF 多帧轨迹 | `msckf_constraint.hpp` | 连续图像同一特征 | **当前只用于质量/诊断，尚未写入宿主 ESKF**；直接把三角化点当固定锚点会重复使用当前观测，已移除该捷径 |
| （可选）光度 Patch | `photometric_constraint.hpp` | 图像纹理 | KLT 几何约束不足时补充 |

## 5. 滤波、地图与输出顺序

```
IMU 传播/去畸变 → 宿主 LiDAR ESKF 迭代
        → 每轮以当前位姿重算视觉投影 J/r，与 LiDAR H/r 相加
        → 宿主更新地图与输出线程
        → VisualPipeline 只消费宿主 world/body cloud 和同一条位姿轨迹
```

视觉线程不修改宿主状态，也不自行提交第二份定位地图；本地地图点仅用于 2D-3D 锚点关联，
并有固定上限。彩色点云按各自扫描时刻和宿主位姿变换，不再把历史云统一改写成最新位姿。

### 5.1 约束写回 Super-LIO ESKF（`visual_b_app`）

`super_lio` 在这里只作为公共库（`super_lio::lio`）。`visual_b_app` 是同进程可执行：
Super-LIO 主干 + B 视觉支路，视觉约束通过 `super_lio` 暴露的通用扩展点写回 18 维 ESKF，
不经过任何话题。单体只有一个 ROS 节点，节点名沿用 `ROSWrapper` 的 `super_lio`，
因此 **B 的配置顶层键必须写 `/**`**（写 `super_livo_visual_b:` 整块不生效，见 §9.11）。

> 配置格式（2026-11-19 统一）：B 的所有 params 文件为
> `/** → ros__parameters → super_livo_visual:` 两段式——① `lio.*` 主干段与上游一字不动，
> ② 视觉支路段收在 `super_livo_visual` 分支下，与方案 A **共用同一套名字**（同类已合并）。
> rcl 会把分支摊平成 `super_livo_visual.<name>`，代码侧由 `getOrDeclare` 里的
> `kVisualParamPrefix` 统一加前缀；命令行 `-p` 覆盖**必须写全名**
> （`-p super_livo_visual.inject:=true`）。下文参数名一律是**分支内短名**（省略前缀）。
> 同一份文件也可直接喂官方 `super_lio_node` 跑纯 LIO（未声明的 override 被静默忽略）。
> 规范全文与 B 旧名 → 新名对照表见根 [README「参数文件规范」](../README.md#参数文件规范ros-2-params-yaml)。
>
> **标定源覆盖（各取所长，最高优先级）**：分支内 `calib.camera_intrinsic_yaml` /
> `calib.fast_calib_result` 给出路径且读取成功时，intrinsic.yaml 内参+畸变与 FAST-Calib
> 外参 Rcl/Pcl 覆盖数据集 yaml 的 `cam_*`/`Rcl`/`Pcl`（`CalibrationOverlayParamSource`
> 装饰器拦在 pipeline→ParamSource 层，A/B 共用 `super_livo_common/calibration_source.hpp`
> loader）；留空/失败沿用 yaml。

```
图像订阅（bgr8 零拷贝浅拷贝 Mat + 消息 keepalive）→ VisualPipeline::submitImage
SuperLIO::onLioOutput / onDenseCloud / degeneracySnapshot → 宿主位姿/点云/退化快照
        → VisualPipeline（前端 + 特征/锚点 + 2D-3D/MSCKF 观测）
        → VisualFactorMailbox（最新帧单槽，序列号 + mutex）
        → SuperLIO::Observe() 每轮迭代调用的外部 6 维位姿观测钩子
        → sum_HTVH += H_visual；sum_HTVr += b_visual（与 LiDAR 同一次 UpdateObserve）
```

映射细节：

| 环节 | 处理 |
| --- | --- |
| 残差符号 | `residual = 观测像素 − 预测像素`，`b = Σw Jᵀ residual`，与宿主 `HTVr` 约定一致 |
| 投影/Jacobian | 直接在宿主 `[δθ_body右, δp_world]` 下求 2×6 J，包含相机-IMU 杆臂 |
| 延迟位姿 | 首轮固定 `T_cs = T_wc⁻¹T_ws`；源位姿随当前位姿联动，6×6 变换含平移-旋转耦合 |
| 噪声 | 使用每条观测的 `variance`（像素 + LiDAR 锚点深度/关联误差），再乘 Huber 与锚点龄期膨胀 |
| 信息上限 | 相对当前位姿协方差的 `visual_info_ratio` 与 rot/pos 绝对 σ 地板共同限幅 |
| 时间门控 | `inject_max_dt`（默认 0.2 s）：图像源时刻与当前 ESKF 时刻差超限则丢弃并计 `过期`；超时帧不做匀速外推 |

两个开关：

- `embed`（旧名 `app.embed_visual`）：是否同进程创建 B 视觉支路（false 时退化为纯 LIO）；
- `inject`（旧名 `app.visual_inject`）：是否把视觉约束注入 ESKF（false 时 B 视觉仍跑，但 `/lio/odom`
  与纯 LIO 逐位一致，可用于回归对比）。

2026-12-05 完整回放（CPU 4–7，RATE=1）：最终 LV 锚点版本的 Retail_Street 为 1302 条
B odom、闭环起终点差 0.030 m、彩色 PCD 8,431,154 点；Bright_Screen_Wall 为 647 条 B odom、
闭环差 0.011 m、PCD 4,253,257 点。两包节点/录制均 rc=0、无 NaN。纯 LIO 对照闭环分别为
0.031 m / 0.014 m；视觉 ON−OFF 的 LIO 位置差均值约 9 mm / 17 mm，与重复跑差异同量级。
这些数字只说明当前数据上的稳定性、重复性和出图完整性，**没有证明视觉带来长期 ATE 提升**。
同一最终版本重复跑（full03/full04）的 B 轨迹平均差：Retail 10 mm（最大 33 mm）、
Bright 31 mm（最大 83 mm）；评估精度时必须把这部分回放/调度散布计入。

当前限制：三维锚点仍来自 LIO 自建地图，不能消除地图已有的低频系统漂移；跨 ID 的历史锚点
继承仍主要依赖像素邻近，长期重复纹理场景需要更严格的深度/多帧一致性验证。Bright 的锚点
重投影残差明显高于 Retail，后续应优先改善锚点质量，而不是继续提高信息倍率。

## 6. ROS2 接口（实际接入，NTU 配置 `config/visual_b_ntu.yaml`）

| Topic | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/left/image_raw`（`image_topic`） | `sensor_msgs/Image` | 订阅 | Patch 前端与着色共用 |
| `lio/odom` | `nav_msgs/Odometry` | 进程内直连 | Super-LIO 位姿 T_wl（状态实为 LiDAR 位姿） |
| `lio/cloud_world` | `sensor_msgs/PointCloud2` | 进程内直连 | 世界系点云（2D-3D 锚点来源） |
| `lio/cloud_body_dense` | `sensor_msgs/PointCloud2` | 进程内直连 | 当帧去畸变扫描（着色用） |
| `/livox/imu`（`imu_topic`） | `sensor_msgs/Imu` | 订阅 | 仅用于启动时钟对齐；传播由宿主 ESKF 负责 |
| `/lio/degeneracy` | `std_msgs/Float64MultiArray` | 进程内快照 | 视觉信息上限的退化严重度（§9.2） |
| `super_livo_visual_b/odom` | `nav_msgs/Odometry` | 发布 | 视觉修正后轨迹 |
| `super_livo_visual_b/path` | `nav_msgs/Path` | 发布 | |
| `super_livo_visual_b/colored_cloud` | `sensor_msgs/PointCloud2` | 发布 | 复用 Colorizer |
| `super_livo_visual_b/odom_rot_refined` | `nav_msgs/Odometry` | 发布 | 仅旋转后处理通道（`rot_refine.enable=true` 时才发，见 §9.9） |

> 单体化（S2）后，表中 `lio/odom`、`lio/cloud_world`、`lio/cloud_body_dense`、`/lio/degeneracy`
> 四项**不再是 DDS 订阅**，而由 `SuperLIO` 的进程内钩子（`onLioOutput` / `onDenseCloud` /
> `degeneracySnapshot`）直接推给 `VisualPipeline`；话题本身仍由 Super-LIO 发布，可用于外部
> 录制与探针。真正订阅的输入只剩图像与 IMU。

## 7. 实施阶段与验收

| 阶段 | 内容 | 验收 |
| --- | --- | --- |
| B1 | 统一状态与延迟地图提交 | 状态/协方差维度一致；插入顺序无位姿错配 |
| B2 | Patch 前端 + 特征生命周期 | 长序列跟踪稳定；特征轨迹可离线检查 |
| B3 | 2D-3D + MSCKF 多帧约束 | 楼梯井累计航向扭曲显著减小；普通场景不劣化 |
| B4 | 可选光度约束 | 纹理弱/几何弱场景的补充收益可量化 |

## 8. 已知限制（需在实现阶段验证）

- 单目多帧视觉存在尺度与特定运动下的可观测性限制，必须与 IMU/LiDAR 联合使用。
- 视觉约束的质量必须以协方差 + 质量指标输出，供融合层按传感器可信度决策。
- 高频 Patch 与金字塔会提升算力开销，需通过特征数、关键帧频率、更新频率控制。

## 9. 退化对抗（当前实现与验证结论）

纪律：不自造退化检测，只消费 Super-LIO 的 `/lio/degeneracy`；Super-LIO 在裁剪输入下
不可复现（同输入终值随机，8 次重复跑实测 LIO 终点 14~794 m），一切对照只看同 bag 内
逐点 |VIS−LIO| 与多跑分布，不引用单次绝对值。

与官方 FAST-LIVO2 的逐维度差异、以及 RK3588 实机上怎么绑核/比指标，见根
[README「与官方 FAST-LIVO2 的差异」与「RK3588 实机对比测试」两节](../README.md)。

### 9.1 LiDAR 地图绝对锚定 + 历史锚点保持

实现在 `constraint/lidar_visual_constraint.*`。2D-3D 约束的三维锚点不再只信"当帧彩色
地图"（漂移地图会把误差原样注入），而是引入跨帧持久的 `anchors_`（feature_id →
`AnchorEntry{xyz, stamp, last_seen}`）：

- 新建特征两级关联：先把**全部持久锚点**投影建栅格（hgrid，8 px cell），命中则优先继承
  历史锚点（`anchored=true`，走 60 px 宽门限）；未命中再退回当前帧漂移地图栅格。
- 关联门限通过才提交锚点并推进 `last_seen`（健康期建立的锚点不会被退化段的漂移观测污染）。
- 过期与容量：`depth.anchor_keep_sec`（旧名 `lv.anchor_keep_sec`；默认 20 s，按 `frame_stamp − last_seen`）清除；
  超过 `max_anchors`（20000）用 `nth_element` 按最久未观测淘汰。
- 效果：退化段观测仍能锚回健康期建立的世界坐标，产生真实纠正力（这是此前缺失的那一环）。

### 9.2 退化感知先验与 sev 映射

`buildLidarPrior`：`Hp = (1−sev)·Hp + sev·Hp_dir`——退化方向松开对 LIO 的信任、垂直方向
收紧。sev 为对数映射 `log(cond/gate.cond_lo)/log(gate.cond_hi/gate.cond_lo)`，默认
`cond_lo=35`、`cond_hi=10000`（本数据集健康段 cond_t≈25~40 → sev≈0；旧默认 10/100 会把
cond_t≈33 误映射成 0.5，健康段就无端松开先验，已修）。完全退化（`n_effect=0`，cond=1e12）
由 `axes>0 || active` 硬触发置 1。注入强度上限：`est.visual_info_ratio=3.0`
（退化时 10.0）+ σ 地板（5 mm / 退化 3 mm），防协方差塌缩。

### 9.3 退化段守卫

`guard.enable=true`：先验否决（LIO 帧间跳变超 `lio_jump_pos=1.0 m` / `lio_jump_rot=0.2618 rad`
且 sev≥`0.9` 时拒绝跟随）+ 速度限幅（`vel_ratio=1.5`、`vel_fallback=3.0`、`vel_abs_cap=6.0`），
日志尾段 `守卫: 先验否决= 速度限幅=` 计数。

> 2026-11 修正：原实现把绝对速度上限挂在 `degen_sev >= sev_threshold(0.9)` 分支内，Super-LIO
> 未发 `/lio/degeneracy` 时该分支永假 ⇒ 上限从未生效（实测 `速度限幅=0`、`|v|` 发散到 125 m/s）。
> 现在绝对上限**无条件生效**，退化段仍按 `vel_ref × vel_ratio` 收紧并再压到绝对上限之下。

### 9.4 验证结论（NTU eee_03 走廊裁剪，Y_HALF=1.2，8 次重复单跑 tag=y12fix2~y12fix9）

单次数字不可复现（LIO 侧尤甚），结论只用**同 bag 配对**与**跨跑分布**表述。

| TAG | B 终点 (m) | 同 bag LIO 终点 (m) | 抑制 | \|B−LIO\| p50 (m) |
| --- | --- | --- | --- | --- |
| y12fix2 | 37.00 | 146.33 | 75% | 0.029 |
| y12fix3 | 106.79 | 184.47 | 42% | 0.025 |
| y12fix4 | 83.31 | 623.83 | 87% | 0.030 |
| y12fix5 | 14.19 | 14.12 | ≈0% | 0.019 |
| y12fix6 | 86.37 | 156.09 | 45% | 0.029 |
| y12fix7 | 8.41 | 14.32 | 41% | 5.521 |
| y12fix8 | 127.81 | 208.09 | 39% | 0.053 |
| y12fix9 | 107.04 | 794.37 | 87% | 0.034 |

1. **方向稳定**：8/8 次 B 不劣于同 bag LIO。唯一没有抑制空间的 y12fix5 是 LIO 本身几乎
   没漂（终点 14 m）的健康跑，B 与它在 0.5% 内持平——视觉介入不破坏健康解。
2. **幅度取决于口径，禁止引用单次数字**：均值 71.4 vs 267.7 m（−73%）；中位数
   84.9 vs 170.3 m（−50%）；逐次比值中位 41.5%、区间 0%~87%。
3. **B 压缩了不可复现性本身**（最硬的一条）：LIO 终点跨跑 14.1~794.4 m（55×），B 只有
   8.4~127.8 m（15×）。随机漂移主要来自 LIO/裁剪链路，绝对锚定把它吸掉大半。

`|B−LIO| p50` 除 y12fix7（5.52 m，B 与 LIO 系统性分开且 B 更准）外均落在 0.02~0.05 m：
健康段 B 紧贴 LIO，纠正力集中在漂移段；介入自 60~70 s 开始，残余误差主要是介入起点偏晚
（退化早期 sev/cond 尚未越门槛）。

待办/疑点：

- 介入偏晚与少量 `lv=0` 帧的原因分析（未排任务）。

### 9.5 日志判据

视觉帧行：

```
视觉帧: obs= tracks= lv= mscfk= used= quality= | 退化 sev= dir= | 注入 λ= cap= scale= dxθ= dxp= σp= σθ= |v|= | 耗时 ms: … | 约束细分 ms: 拷贝地图= 投影建栅格= 法方程= 选轨= mscfk= | 轨迹池= 观测= 最长= 配对= | 地图点数= | 守卫: 先验否决= 速度限幅=
```

注意 `tracks=` 是 MSCKF 选轨输入数、`lv=` 是 2D-3D 约束数；`选轨=` 仅计
`keyframe_manager_->constraintTracks` 一段；`轨迹池/观测/最长/配对` 来自
`KeyframeManager::trackPoolStats()`（配对=Σn(n−1)/2，即视差扫描的 acos 次数上限）。

### 9.6 选轨耗时：视差扫描 O(n²)（已定位并修复）

- **CPU 挤占假设不成立**：B 单跑（tag=y12hist2）与双套并跑的分布几乎逐项相同
  （p90 258 vs 264 ms、max 422 vs 410 ms、>50 ms 帧数 43/179 vs 43/181）→ 是真算得慢。
- **根因**：低视差段没有任何轨迹达到 `msckf.min_parallax_deg`，`parallaxDeg` 的"达标即退出"
  永不触发，每条轨迹跑满 O(n²)；叠加 §9.1 的历史锚点使长期轨迹观测数涨到 99~275，单帧配对数
  达 0.9M~7.2M（406 ms / 7.2M ≈ 56 ns/对，成本模型闭合）。
- **修复**（`feature_track.*`）：`kMaxObservations=16` 截断（保留首帧 + 最近 15 帧——首帧必须
  留住，否则 LV 约束 `observations.front()` 的历史锚点路径失效）+ 视差结果缓存：追加观测只把
  缓存置为失效，查询时按上限规模（最多 120 对）全量重建。
  **不要**在 `addObservation` 里增量算配对：实测段错误，gdb 栈停在 `pairAngleDeg`；截断后每帧
  最坏 200 轨迹 × 120 对 ≈ 1.5 ms，增量缓存属多余优化。
- **效果**：8 次重复单跑 `>50 ms 帧数 = 0/176~178`，选轨 p50 0.3~0.5 ms、max ≤3.0 ms。
- **语义变化**：参与 MSCKF 的轨迹观测史被限制在 16 帧（约束强度略降），基线一律按
  tag=y12fix* 重跑，修复前的 y12hist* 数字不再可比。

### 9.7 Patch 前端：单层 SSD → 金字塔 LK

**症状**：Retail_Street 手持快速转动时，帧间光流中位 **6~25 px**（远超默认 `search_radius=9` 的
5×5 块匹配搜索域）。同批特征用 `calcOpticalFlowPyrLK` 复算，位移差中位 **6~16 px**、
**94~100%** 特征差 >3 px ⇒ 视觉相对旋转偏差 **1.5~2°**（真实值的数倍），修正器被推向错方向。

**修复**（`src/frontend/patch_tracker.cpp`）：

- 光流改 `cv::calcOpticalFlowPyrLK`：窗口 `2*search_radius+1`（默认 9×9）、
  `maxLevel = pyramid_levels-1`（默认 4 层）、亚像素终止 30 次 / 0.01 px；
- 保留原有"NCC/SSD 打分 + `lssd_threshold` 门限"做二次筛选，角点补充、`min_distance` 去重不变；
- `reset()` 同时释放 `prev_gray_`，避免首帧与上一条序列的灰度图做光流。

**语义变化**：`search_radius` 从"SSD 搜索半径"变为"LK 窗口半边长"；`pyramid_levels` 此前只是
声明、从未参与计算，现在真正生效。跟踪点数与内点率的变化见 §9.8 的 Retail 跑批。

### 9.8 `b_own` 三层修复：速度观测、守卫与 10 Hz 同频

**症状**：Retail_Street 中间段起自建轨迹停止推进，彩色点云只覆盖前段（**6,334,382** 点，全段应为
**17,113,313** 点）；日志 `守卫: 速度限幅=0` 但 `|v|` 发散到 **125 m/s**。

**三层原因与修复**：

1. **守卫死代码**：绝对速度上限写在 `degen_sev >= sev_threshold(0.9)` 分支内，Super-LIO 不发
   `/lio/degeneracy` 时该分支永假。改为无条件生效，上限 3.0 → **6.0 m/s**（退化段仍按
   `vel_ref × vel_ratio` 收紧）。
2. **速度无观测**：原先只在先验帧才写速度观测，LIO 高频先验下 `b_own` 长期裸积分。新增
   `lioVelocity()` 用 **0.1 s 基线差分**注入（`lv.prior_vel_sigma=0.25`，该记录为改名前命名，现名
   `update.prior_vel_sigma`），并把
   `lidarUpdate` 的传播步数按实际先验间隔放宽（`k = min(10, max(1, dt/0.1))`）。
3. **own 与 `/lio/odom` 不同频**：`pushOwnPoseSample()` 改为零阶保持，own 帧与 LIO 帧一一对应；
   own 发布前用 `color.own_res_max_pos=0.5 m` / `own_res_max_rot=0.035 rad` 做信任域截断，
   超限时退化为"最近 LIO 位姿"而不是硬拼接。

**效果**：彩色点云 6,334,382 → **17,113,313** 点，末帧上色率 **71.1%**；`|v|` 峰值 6.21
（`速度限幅` 393 次，属安全网生效而非观测缺失）。

**边界**：`b_own` 仍是双位姿源拼接，只能说明"自己的轨迹不再断"，不能当作"B 优于 b_lio"的判据
（层裂来自两个位姿源，见 §8.3）。

### 9.9 旋转后处理通道（`rot_refine`，默认关）

- **组成**：`rotation_estimator`（P0-F `estimate_rotation_d` 的 C++ 移植：带深度项的 6 参数
  IRLS/LM，只依赖 Eigen）+ `rotation_refiner`（滑窗鲁棒融合，λ=0.30、Huber、IRLS）；
- **作用面**：只修正**发布旋转**，位置透传，不回写 ESIKF、不改地图、不影响色彩化；输出话题
  `super_livo_visual_b/odom_rot_refined`；`rot_refine.enable=false` 时零开销；
- **参数**：`window=15`、`sigma_prior_deg=0.30`、`sigma_accel_deg=0.50`、`clip_deg=0.30`、
  `min_pairs=40`、`noise_mode=w3|cov`、`slew_factor`、`dump_csv`；
- **终判**（eee_01，Δt=0.1 s，与 §36.18 的区间旋转 RPE 同口径）：默认 w3 档 RMS **0.2864°**，
  略差于 LIO 的 **0.2810°**（偏航 0.0385 → 0.0532°）；换成实测噪声（σ=0.3° +
  `px_med≤1.0 ∧ n_inl≥100`）后 RMS **0.2573°（−8.4%）**、中位 0.1100°，但偏航退化到 0.0469°
  ⇒ **默认关闭**，仅保留开关与产物供后续噪声模型改进后复核；
- **原因**：视觉噪声被低估 40–100×——W3 主轴 0.0235/0.0278/0.0567°，而实测残差稳健 σ 为
  0.3001/0.2194/0.1499°，`|u|` 中位 0.2027°、**44% 帧顶到 clip 0.30°**。

### 9.10 Retail_Street 现状态跑批（2026-11-16）

同 bag、单变量（`exp_records.md` §37）：

| 轮次 | `pcd.save_interval_sec` | `/lio/odom` 条数 | 路径长度 | 闭环误差 | 注入生效 | 彩色 PCD |
| --- | --- | --- | --- | --- | --- | --- |
| 默认 | 30 | 1293 | 66.83 m | 23.0 mm | 1248/1283（97.3%） | 16,815,272 点 / 269 MB |
| 不落盘 | 0 | 1308 | 66.81 m | 34.2 mm | 1281 | 无（SIGINT 无响应） |
| reliable QoS | 0（轮 2 基础上） | 1316 | 66.82 m | 35.0 mm | 1299 | 无 |

- 三轮融合轨迹与 11-14 旧代码 B **无回归**（66.80–66.83 m / 闭环 23–35 mm）；
- **未解决①**：`t≈42 s` 处 **3.2 s 数据时间空洞**（三轮与 11-14 旧运行同样存在）。原始 bag 该段
  lidar/imu/image 全连续（最大间隔 0.1195 s）⇒ 丢样在消费侧，根因未定位；reliable QoS 未消除；
- **未解决②**（**已于 2026-11-19 关闭，见 §9.11**）：`visual_b_app` 收到 SIGINT 无响应（45 s 后 SIGKILL，析构落盘不执行）⇒ 点云只能靠
  `pcd.save_interval_sec` 周期落盘；`save_interval=0` 时无 PCD 属预期；
- **注意**：第三轮 B 自有 odom 异常（85.37 m / 闭环 16.35 m / z 到 −2.99 m），同轮 `/lio/odom` 正常，
  归因未定，引用该轮 `b_own` 数字前须先查。

### 9.11 单体化后的接线补齐与退出同步落盘（2026-11-19）

B 收敛为单进程单节点（`visual_b_app` = `ROSWrapper` + `VisualPipeline`，见 §5.1）后，
本轮补齐两处环节缺口并修掉 §9.10 的未解决②。

**① 配置顶层键**：单体只有一个节点，名字是 `super_lio`。三份数据集配置
`visual_b_move.yaml` / `visual_b_rtk.yaml` / `visual_b_room.yaml` 的顶层键原写
`super_livo_visual_b:`，`ros2 run` 起单进程时整块不匹配 ⇒ 内参、`img_time_offset`、
各开关全部回落默认值且**不报错**。已统一改为 `/**`（`visual_b_params.yaml`、
`visual_b_ntu.yaml` 原本就是 `/**`），CLI `-p` 覆盖仍优先于 YAML（实测生效）。

> 同批（2026-11-19）进一步统一为 `/** → ros__parameters → super_livo_visual:`：视觉参数全部收进
> `super_livo_visual` 分支，B 的 `lv.*` / `app.*` / `est.enable_visual` 并入方案 A 的同类命名
> （`reproj.*` / `depth.*` / `update.*` 与分支根的 `embed` / `inject` / `inject_max_dt`），
> 摊平后真实参数名带 `super_livo_visual.` 前缀，`-p` 覆盖必须写全名。改名表与验收见根
> [README「参数文件规范」](../README.md#参数文件规范ros-2-params-yaml) 与
> [exp_records §40](../experiments/exp_records.md)。本节下方记录的旧名保留为当时的实称。

**② 跑批脚本**：`experiments/scripts/paper_matrix/run_one.sh` 的 b 臂原起
`super_lio_node` + `visual_b_node` 两个进程，现改为单个 `visual_b_app`、同时喂
LIO 与视觉两份 params-file（不再 `sleep 6` 等主干）；残留清理正则与
`tools/ros_batch_guard.sh` 的 `_LIVEPAT` 同步加入 `visual_b_app`。

**③ 启动时间对齐随单体继承**：图像 / IMU / odom 三路都直推进 `VisualPipeline`，
对齐样本链完整、`align.enable` 默认开。离线回放时系统钟与图像 header 相差约 15.5 万秒，
物理上无法恢复雷达钟域，按设计放弃并回退配置值，日志形如
`启动时间对齐放弃：系统钟与图像 header 相差 155602.2 s…沿用配置 img_time_offset=-204701439.493700 s`。

**④ 退出同步落盘**：新增 `VisualPipeline::shutdownAndSave()` —— 先停 worker/save 线程、
补完尾段帧，再**同步**写出最终彩色地图；shutdown 钩子、`main` 收口与析构共用，
`std::call_once` 保证幂等且后到者阻塞到写盘完成。此前退出那次保存投给异步 save 线程，
进程随即退出、线程被杀：test4 全量（96 s）跑批 `pcd/` 只有目录没有文件，
15 s smoke 因图小才侥幸写完。`flush()` 同时改为停机后立即返回，不再白等 30 s。

**验证**（test4/b 全量 1x，FastDDS、`ROS_DOMAIN_ID=95`）：`pcd=56M files=1`
（3,642,499 点）、`odom_rows=502`、`latency_lines=1407`、`dt_img_cloud=+0.0035 s`。

**口径变化提醒**：单体路径 `inject`（现名 `super_livo_visual.inject`，本条记录时叫
`app.visual_inject`）默认 `true`，b 臂从此**真正把视觉约束写回
ESKF**；而 `paper_20261119` 的 B 数据出自双进程跑批（跨进程无法注入）。两者不可混比，
论文矩阵的 B 行需用单体形态重跑。
