# 方案 C · 直接法视觉前端（独立 VIO + 可选 LIO 米制锚定）

方案 C 包含两条相互隔离的路径：

1. **独立 VIO**：只消费相机 + IMU，执行单目 bootstrap、尺度/重力/bias 对齐和
   固定滑窗光度 BA，不依赖 LiDAR 深度或 LIO 位姿。
2. **LIO 米制视觉前端**：显式启用 `depth.lio_metric=true` 或 `VC_LIO_METRIC=1` 后，
   按图像时间查询 LIO 的插值 `T_wi/T_ic` 和米制扫描深度；C 继续负责选点、直接法
   跟踪、异常点剔除和当前像素观测，D 侧 exporter 负责生成可重试的重投影因子。

`super_livo_visual_c` 本体不链接 Super-LIO，也不直接订阅 `/lio/*`；LIO 数据通过
pipeline 的位姿/深度回调输入。许可为 MIT。旧的 `super_livo_visual_c_bridge`
适配包仍保留，通过 Super-LIO 的 `ExternalObserve()` / `UpdateObserveFull()`
接入；当前 FL2 分组实验主要使用
`solution_d_fastlivo2/ws_src/visual_factor_adapters` 中的 C exporter。

> **阶段结论（2026-12-12）**：米制链路已在 R1 后的完整 Retail 回放中实现
> published/applied 最大断档 1.70/1.90 s、0 崩溃/段错误/fatal/IMU loopback，
> 坐标、深度、索引、代际、ID 耗尽、C session 重启和重试契约均有回归覆盖。
> 这只证明单 bag 的机制连续性与健康，不证明多场景长期稳定或轨迹精度收益；
> 没有真值时不报告 ATE 或绝对精度提升，也不把 LIO 宿主轨迹当作 C 的轨迹精度。

## 构建

```bash
cd ~/git/Super-LIVO
source /opt/ros/humble/setup.bash
colcon build --packages-select super_livo_visual_c --cmake-args -DCMAKE_BUILD_TYPE=Release
```

**必须使用 `-DCMAKE_BUILD_TYPE=Release`**：后端含大量 Eigen/Ceres 稠密运算，
Debug 模式（无优化 + 边界检查）实测慢一个数量级以上，无法满足在线运行。

单元测试：当前 C 包有 **13 个 CTest 套件**，包括 `test_external_depth`、
`test_reprojection_factor` 和 `test_metric_tracking`。R1 整改后于 2026-12-12
复跑 **13/13 通过**；D 的 ABI/depth 2/2，C-only Release exporter 侧
adapters/retry/reset **3/3 通过**。米制生命周期测试覆盖同一连续场景的
C reset×2→LIO reset、ID 耗尽前安全换代、C estimator/进程 sequence+map
generation 重启、外参代际、可见性索引对齐、过期/空金字塔/基线不足/不可见
host，以及无 pose 阻断和恢复发布。

```bash
ctest --test-dir <build_c_current> --output-on-failure
```

若直接使用 `colcon test`，以当前构建目录的实际测试清单为准；不要沿用历史文档
中“10 个套件、初始化用例失败”的旧状态。

```bash
colcon test --packages-select super_livo_visual_c super_livo_visual_c_bridge
colcon test-result --verbose
```

## 运行

```bash
source install/setup.bash
ros2 launch super_livo_visual_c run_c.launch.py
# 回放数据（示例：Retail_Street）
ros2 bag play <bag_path>
```

Retail_Street 的确定性离线入口（直接读 bag，不经过 DDS；自动禁用另一台相机的
内参 overlay）：

```bash
bash tools/run_vio_c_retail.sh vio_c_retail
# 产物：~/p2_tmp/vc_offline/odom_<TAG>.tum
#       ~/slam_data/output/visual_c/landmarks.pcd
```

该入口就是“单独 VIO”能力：不需要启动 Super-LIO，也不读取任何点云或 `/lio/*`。

## LIO 米制视觉模式（当前实验主线）

显式启用，默认关闭：

```bash
export VC_LIO_METRIC=1
# 或 YAML：super_livo_visual.depth.lio_metric: true
```

`VC_LIO_METRIC` 沿用“变量存在即覆盖”的旧语义，因此 `VC_LIO_METRIC=0` **仍会启用**；
需要关闭时请 `unset VC_LIO_METRIC` 并显式设置 `depth.lio_metric: false`。实验脚本
`run_group_c_metric_diag.sh` 已把 `VC_LIO_METRIC=0` 转换为 unset + false，并在
manifest 记录 `depth_lio_metric_effective`。

该模式与独立 VIO 的区别：

| 项目 | 独立 VIO | LIO 米制模式 |
|---|---|---|
| host/current 位姿初值 | bootstrap、IMU 传播和 VO | 按图像时间插值的 LIO `T_wi/T_ic` |
| 尺度来源 | 单目初始化 + 后续 VIO 对齐 | LIO 米制几何和扫描深度 |
| 新点深度 | 单目 stereo / 后续 BA | 优先 LIO 扫描；无扫描命中时才用米制 stereo |
| 因子导出条件 | 依赖旧 VIO 尺度有效等状态 | 有效米制 host、射线、深度和跟踪观测即可，不等待旧全局对齐 |
| 地图恢复 | `resetToBootstrap` | 独立的米制地图 generation 重建，不回到单目 bootstrap |

每个 landmark 保存 `host_stamp`、host `T_wc`、host 金字塔、单位射线 `bearing`、
逆径向深度 `rho`、地图代际和深度来源。坐标约定为：

```text
p_c = bearing / rho
||bearing|| = 1
z_c = bearing.z() / rho
rho = bearing.z() / z_c
```

注意：`rho=1/depth` 只适用于 `depth=||p_c||` 的径向距离口径；光学轴 z 必须带
`bearing.z()`。exporter 会重新查询每个 host stamp 的 LIO 位姿和扫描，不直接相信
C 的独立 VIO 世界坐标。

常用参数（`super_livo_visual.depth`）：

| 参数 | 当前默认 | 说明 |
|---|---:|---|
| `lio_metric` | `false` | 米制前端总开关；环境变量 `VC_LIO_METRIC=1` 可启用 |
| `lio_metric_max_pose_gap_s` | `0.30` | 位姿历史最大允许间隔 |
| `lio_metric_min_host_interval_s` | `0.15` | 新 host 的最小时间间隔 |
| `lio_metric_max_point_age_s` | `10.0` | 过期 host 点不参与跟踪/发布 |
| `lio_metric_max_track_baseline_m` | `4.0` | 当前 LIO 相机位置距 host 超过该值时不跟踪；`<=0` 关闭，属于实验性资格门 |
| `lio_metric_min_active_points` | `40` | 可见候选不足时触发地图饥饿判断 |
| `lio_metric_target_coverage` | `180` | 新 host 选点目标，不是降低质量的理由 |
| `lio_metric_reset_after_tracking_failures` | `3` | 连续视觉失败后的重建阈值 |

D exporter 的一致性参数 `c.metric_depth_ratio_min/max` 默认 `0.5/2.0`，只对米制
快照和有效 `rho` 生效：扫描光学轴 z 与 C 光学轴 z 之比越界时拒绝该射线并计入
`depth_inconsistent`，不会用扫描深度强行替换明显不一致的 C 几何。

诊断环境变量：

- `VC_C_METRIC_TRACE=1`：帧位姿、候选、host、reset 和摘要；
- `VC_C_METRIC_POINT_TRACE=1`：每帧一个 LIO 初值投影最差的点，分别输出 C 自洽
  重投影误差和 LIO 位姿下误差，用于区分内部索引错误与 C–LIO 位姿差异。

### 当前实验结果边界

`CALIGN_metric18full` 曾达到最大因子断档 2.7 s、无 >3 s 断档；但该 run 早于后续
rho、索引和 FIFO/外参修复。`CALIGN_metric23full` 出现最大 7.9 s 断档后，定位到
exporter 的两个重复计算问题并修复：

1. 每个快照 `scans.assign(...)` 深拷贝最多 120 帧扫描历史；改为共享只读
   `shared_ptr<const ScanFrame>`，快照只复制句柄。
2. 每条射线都重新遍历整帧世界点云；新增 `ProjectedDepthIndex`，按
   `(host pose, scan, intrinsics, depth range)` 复用一次投影分桶。查询仍执行相同的
   像素半径和最小光学轴 z 规则；1200 组随机查询与旧全云实现逐项等价测试通过。

`CALIGN_metric24a` 覆盖原 500–515 s 故障段，最大断档 1.7 s、无 >3 s 断档。
完整 `CALIGN_metric35full` 导出 561、accepted/applied 376，最大断档 1.6 s、
无 >3 s 断档、3 次地图重置；但该次有 123 次 IMU loopback，被实验汇总标记为
环境无效，只能作为机制证据，不能作为最终参数对比结论。

**不得通过放宽 `max_factor_age_s`、匹配、内点或深度质量门限改善数量。**

#### 2026-12-12：退出崩溃的分配 ABI 根因与最新完整 run

此前 `LIVMapper::~LIVMapper` / PCL 点云释放阶段的 SIGSEGV 已定位为 FL2 native
`-march=native` 与系统 PCL/Eigen 分配配置不一致：前者使用 32 字节 handmade
aligned free，后者显式实例化的 VoxelGrid/点向量使用 Ubuntu 的 16 字节
malloc-compatible 存储。无 C 注入也会崩溃，因此不是 C 因子求解导致。

两个默认开关现已改为 `OFF`：

- `third_party/FAST-LIVO2-ROS2/CMakeLists.txt: FL2_ENABLE_NATIVE_ARCH`
- `solution_d_fastlivo2/ws_src/fast_livo_split/CMakeLists.txt: FAST_LIVO_SPLIT_FL2_NATIVE_FLAGS`

已有 CMake cache 可能保留旧的 `ON`，仅修改默认值不会自动切换；必须显式配置
`-DFL2_ENABLE_NATIVE_ARCH=OFF -DFAST_LIVO_SPLIT_FL2_NATIVE_FLAGS=OFF` 或使用新构建目录。
x86_64 + 系统 PCL 配置下，`test_split_types` 断言 Eigen 为 16/16 且
`EIGEN_MALLOC_ALREADY_ALIGNED=1`，并实际执行 `pcl::VoxelGrid<pcl::PointXYZI>`
过滤、云替换和析构。`CALIGN_segv50portable` 纯 LIO 对照与
`CALIGN_metric52full` 完整 C+LIO run 均为 0 节点死亡、0 段错误、0 fatal、
0 IMU loopback；这支持上述根因和修复，但不等于所有机器/自定义 PCL 都已验证。

`CALIGN_metric52full`（完整 135.47 s bag、0.5×、自然播放完成、`play_rc=0`）：

- 660 个 C 帧；627 帧跟踪成功，`pool=0` 为 0，最长连续跟踪失败约 0.30 s；
  2 次可恢复的视觉失败 map reset，三个 map generation 均在约 0.10 s 内恢复跟踪。
- 627 个有观测快照并全部 published；394 次 LIO applied。published/applied
  最大时间断档分别约 1.20/1.80 s，均无 >3 s 或 >10 s 断档；前/中/后三段
  published 为 232/205/190，applied 为 159/124/111。
- accepted 因子 `r_same_before_mean_px` 中位 3.866、p95 9.032；
  SSE after/before≈0.9690。该量只描述通过门控的因子，不是 ATE 或精度提升证据。
- 同 run `CALIGN_post_colored.pcd` 独立重载：2,430,404 点、stride=16、
  payload 精确，XYZ 全部有限、RGB 全部非黑；SHA256
  `bfcbff2f94cb2c75b364861aedbd0e61bbfcf131a988e384115ef0df3fa1159f`。

最终机制 A/B 为 `CALIGN_ab55off` / `CALIGN_ab56on`：相同前 100 墙钟秒、
0.5×、CPU 4–7、offset 0.1、`init_only`，仅 `depth.lio_metric` 不同；两组均有效。
全量 export 记录为 off/on published 39/297、applied 27/197，但有效覆盖区间不同。
在固定的 38.4 s 后初始化窗口（至共同 C 轨迹终点）中，off/on published 39/230、
applied 27/139；off 最后 published/applied 后静默约 28.6/29.1 s，on 到末端仍连续。
双方均有成功 published 的 8.9 s 交集内，off/on 为 39/55 published、27/33 applied。
这些是事后短窗口机制证据，不能外推长期稳定性；两组通过门控的观测集合不同，
残差不是配对精度、ATE 或绝对精度证据。详见
`/home/ywj/slam_data/output/c_test_opt_20261211/ab55_ab56_comparison.json`。

#### R1 整改后的最终完整 run：`CALIGN_metric57final`

该 run 使用包含 ID 耗尽保护、snapshot `lio_generation/T_w_i/T_i_c` 和
C-session restart 检测的最终源码；exporter 为 **Release** 的 C-only 隔离构建，
不是工作区原始全方案构建。完整 bag 自然播放，`play_rc=0`、0 死亡/段错误/fatal/
IMU loopback，`valid_for_parameter_comparison=true`：

- 594 个有观测快照全部 published，380 applied、12 stale；published/applied
  最大断档约 1.70/1.90 s，均无 >3 s 或 >10 s 断档；前/中/后 published
  213/191/190、applied 149/117/114。
- 630 个 `[cmf]` 帧中 594 帧跟踪成功，`pool=0` 为 0；2 次视觉失败 map reset
  均约 0.10 s 恢复。仍有 3 次图像队列丢帧（qsize 34–41），但未形成 >3 s
  导出/applied 断档，不能称为“零丢帧”。
- 建 host 阶段 325 帧共 `dq=233,982/dhit=69,591`；external CSV 原始查询
  233,982 次，valid=69,672、no_projection_hit=164,310、z>30 m=81，其余为后续
  参考/一致性过滤。发布快照的 export 汇总则是 observations=119,591、
  depth_hit=107,264、depth_miss=12,327；两个阶段不可混用。
- accepted 因子 before mean px 中位 3.813、p95 8.663，SSE after/before≈0.9620；
  只说明通过门控的残差变化，**不是 ATE、配对精度或精度提升证据**。
- 同 run PCD：2,333,730 点、stride=16，header 声明容量与实际 payload 均为
  37,339,680 B；XYZ 全部有限、RGB 全部非黑。SHA256
  `5a20f63ebee950718d3ab7bbf32905074c3bf793a12d332d6f96fe7b70d24f7c`。
- 运行结束后才记录磁盘 ELF 哈希，未采集本次 `/proc/<pid>/exe`，因此不能把
  manifest 的默认 overlay 哈希或事后 ELF 哈希冒充运行时权威核验。

`CALIGN_metric56final` 因使用未优化的 Debug C 构建且误传安装前缀给
`visual_c_overlay`（该参数应为 YAML 文件），出现严重队列积压、0 published 和
16 次 IMU loopback，只保留为无效诊断，不替代 `metric57final`。

A/B 的 provenance 也有明确边界：`ab55off/ab56on` 的 exporter/adapter 哈希一致，
但实际 LIO `/proc` 哈希未采集；manifest 的 `bfd4cf…` 属于默认 `overlay` 路径，
不能当作实际选择的 `overlay_portable` 进程哈希，也不能声称 A/B 与
`metric52full` 的 `/proc` LIO `95840d…` 或 R1 后 exporter 完全同版本。

LIO/C reset 覆盖已补齐：同一真实 C 前端连续执行 C reset/recover×2 后推进
LIO generation 并恢复，随后进入真实 exporter claim/reset 状态机；测试还覆盖
倒退时间触发 LIO reset、清 history/scans/FIFO/retry/payload、旧 claim 失效及
同 key 新代际 payload 保护。C sequence 与 map generation 同时回退被识别为
C estimator/进程新会话，旧 retry/payload/高水位清空，但仍连续的 LIO history
保留。`VisualFactor` 消息本身没有 map/LIO generation 字段，代际断言位于
snapshot、retry 和 claim 层。最终测试为 C 13/13、D ABI/depth 2/2、
exporter/adapters/retry/reset 3/3。

## 可选 Super-LIO 直接视觉桥接（2026-12-06，历史路径）

构建 C 包与桥接包（桥接包使用 C++20，与当前 Super-LIO ABI 一致）：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
MAKEFLAGS=-j2 colcon build --base-paths solution_c_high_precision_vio \
  --packages-select super_livo_visual_c super_livo_visual_c_bridge \
  --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
```

三种模式由 `c.enable_visual` 与 `c.inject` 控制：

| 模式 | 参数 | 行为 |
|---|---|---|
| off（默认） | `enable_visual=false` | 不创建 visual_c，纯 LIO，无视觉线程副作用 |
| shadow | `enable_visual=true,inject=false` | VIO、host-LIO 锚定、门控与 Jacobian 组装照常执行，但不更新 ESKF |
| inject | `enable_visual=true,inject=true` | 对通过门控的稀疏重投影因子执行直接更新 |

确定性全量离线入口（不经过 DDS，固定消息顺序与单线程数值库）：

```bash
bash tools/run_c_livo_offline.sh off0    off    8,9 ~/p2_tmp/c_lio_offline
bash tools/run_c_livo_offline.sh shadow0 shadow 8,9 ~/p2_tmp/c_lio_offline
bash tools/run_c_livo_offline.sh inject0 inject 8,9 ~/p2_tmp/c_lio_offline
```

在线隔离回放仍使用 `tools/run_c_livo_retail.sh`，需指定独立 CPU 集合与
`ROS_DOMAIN_ID`；不要在其他 agent 的跑批环境中使用默认域或 `pkill`。

因子使用 visual_c 的 host 相机单位射线、逆深度和当前像素，在 host 时刻用
**LIO 位姿**把地标固定到 LIO 世界，因此不需要 visual_c→LIO 的全局 Sim3。
门控包括 0.20s 新鲜度、尺度有效、质量、0.4–30m 深度、相机后方、出界、
80px 残差、Huber、信息上限和每快照最多 120 条的确定性抽稀。
这些参数是当前实验配置，不代表已经优化到可部署水平。

结果与限制见 `super_livo_visual_c/ITERATION_LOG.md` Iteration 33–34 第 5 节：
最终重复离线实验轨迹完全可复现，空输入回退与恢复门控通过；全量 inject 后
固定 host 投影 RMSE 仅增加约 0.22px、部分分段/P90 改善，但 0.5/1/2s RPE 与
APE 均变差，终点只改善约 1.3mm，因此没有达到稳定净收益门槛。配对残差下降
说明 ESKF 更新有效，问题在视觉观测与 LIO 几何的一致性。**不要通过放大权重、
放宽门限或只挑改善分段把当前结果包装成收益。**

统一图像端评测工具：

```bash
python3 tools/c_image_snapshot.py --source visual_c --input odom.tum \
  --extrinsics ~/p2_tmp/c_extrinsics_verified.json --output snapshot.json
python3 tools/c_evaluate_snapshots.py --help
python3 -m unittest -v tools.test_c_image_snapshot tools.test_c_evaluate_snapshots
```

DM-VIO（GPL-3.0，外部路径 `/home/ywj/third_party/dm-vio`）只作为独立离线
基准；本仓库不复制其源码，也不把其尺度失败的轨迹注入 Super-LIO。

## 与 LIVO 的历史边界（2026-12-04）

仓库当前可运行的 LIVO 入口是 `tools/run_livo_retail.sh`：同一个 `visual_a_app`
进程内运行 Super-LIO 主干与方案 A 视觉着色，默认 `inject=false`，即
**Super-LIO 负责位姿/几何建图，相机负责给 LiDAR 点云染色**；需要实验视觉修正
时显式传第三个参数 `true`（B 方案的紧耦合注入另见 solution_b）。

C 暂时**不并入**该 LIVO 主链路，原因是当前精度不满足融合门槛：

- 独立 C 在 Retail_Street 上 APE 4.87 m（Sim3 对齐），路径 130 m vs 参考 67 m；
- 同一 bag 的 Super-LIO APE 0.020 m、scale 1.004；
- 将 C 轨迹用全程 Sim3 对齐到 LIO 后，残差仍有 4.85 m；C 地图点到 LIO 地图的
  最近邻距离中位数 3.68 m（仅 18.4% 在 1 m 内）。

两套估计器还共用同一份 IMU，误差不独立，不能把 C 的协方差当作独立观测直接
加权。等 C 的局部相对运动精度与尺度稳定性达到可验证的增益后，再做轨迹级融合
（保守协方差交集或统一 LIO-VIO 优化）；在此之前强行注入只会损害 LIO。
**独立 VIO 入口与上述 LIVO 入口互不依赖，两者都保留。**

## 话题接口

| 方向 | 话题 | 类型 |
|------|------|------|
| 订阅 | `image_topic`（默认 `/left_camera/image`） | `sensor_msgs/Image` |
| 订阅 | `imu_topic`（默认 `/livox/imu`，Mid-360 内置 IMU） | `sensor_msgs/Imu` |
| 发布 | `super_livo_visual_c/odom` | `nav_msgs/Odometry`（frame: world→imu） |
| 发布 | `super_livo_visual_c/path` | `nav_msgs/Path`（frame: world） |
| TF   | `world` → `imu` | `geometry_msgs/TransformStamped`（`odom.enable_tf`） |

图像时间戳口径与 A/B 方案一致：`stamp = header.stamp + img_time_offset`。

### 输出能力一览

当前对外输出：

- **位姿**：odom 话题（pose 部分）+ path + TF + TUM 落盘（`odom.tum_save_dir`，
  格式 `timestamp tx ty tz qx qy qz qw`，IMU 体位姿 T_w_i，秒）。
- **诊断日志**：log 回调（跟踪质量、BA cost、对齐诊断、速度差分决策等）。

内部已估计、尚未导出（导出均为小改动）：

- **速度**：滑窗 KF 速度 `v`（VIO 模式下有效）与传播参考速度——可填入
  Odometry.twist 或追加 TUM 8 列。
- **IMU bias**：每 KF 的 `bg/ba`（陀螺/加计零偏）。
- **曝光仿射参数**：每 KF 的 `affine_a/b`。
- **稀疏点云**：地标池为 host-KF + 单位射线 + 逆深度（1/z）参数化，
  `p_w = T_w_host · (bearing / rho)` 即得 world 系 3D 点；可发布
  `PointCloud2`（带 host 图案灰度作 intensity）或退出时落 PLY。
  注意是**稀疏**视觉地标（活跃点 ~1200 上限量级），非激光稠密点云。

## 输出

- TUM 轨迹：`odom.tum_save_dir`（默认 `/home/ywj/slam_data/output/visual_c`），
  格式 `timestamp tx ty tz qx qy qz qw`（IMU 体位姿 T_w_i，秒）。
- 评测口径（evo）：

```bash
evo_traj tum est.txt --ref groundtruth.txt --align --t_max_diff 0.05 -v
evo_ape tum groundtruth.txt est.txt --align --correct_scale -v   # APE RMSE
evo_rpe tum groundtruth.txt est.txt --align -v                   # RPE
```

## 模块结构

```
frontend/   point_selector（梯度网格选点）、direct_tracker（GN 光度对齐）、
            pyramid（CV_32F 金字塔；sample() 返回双线性面元精确导数）
map/        stereo_depth（1D 极线光度搜索初始化逆深度）
keyframe/   keyframe_selector（光流/旋转/可见度判据 + 曝光强制帧）
init/       visual_bootstrap（静止检测 → essential 矩阵 → 三角化）、
            vio_aligner（视觉尺度 + 重力 + IMU bias 联合对齐）
imu/        preintegration（Forster 口径 9 维协方差传播）、imu_buffer
backend/    sliding_window（Ceres 光度 BA，光度仿射 a/b 联合估计）、
            imu_factor（15 维预积分残差，解析雅可比）、
            photometric_factor（8 点 pattern，解析雅可比）、
            marginalization（Schur LLᵀ 先验，SE3 切空间流形）、
            se3_param（ceres 2.0 LocalParameterization 适配层）
trajectory/ tum_writer
```

## 参数表（config/visual_c_params.yaml，`super_livo_visual.*` 前缀）

### 标定与输入

| 参数 | 默认 | 说明 |
|------|------|------|
| `image_topic` / `imu_topic` | `/left_camera/image` / `/livox/imu` | 输入话题 |
| `img_time_offset` | 0.1 s | 图像时间戳补偿 |
| `scale` | 0.5 | 图像缩放；内参按 scale 同步缩放 |
| `cam_fx/fy/cx/cy` `cam_d` | Retail 相机 | scale 后口径；`calib.camera_intrinsic_yaml` 有值时被 overlay 覆盖 |
| `calib.T_imu_cam` | 单位阵 | 相机在 IMU 系位姿（行优先 4×4）。**实机必须重新标定** |
| `imu.gyro_noise` 等 4 项 | 对齐 retail_lio.yaml | 连续噪声密度（σ/√dt 口径进协方差） |
| `imu.gravity_norm` | 9.7946 | 初始化对齐时的重力模长约束 |

### 前端 / 关键帧 / 深度

| 参数 | 默认 | 说明 |
|------|------|------|
| `frontend.pyramid_levels` | 4 | 粗到细 |
| `frontend.block_size` / `max_active_points` | 16 / 1200 | 选点网格与上限 |
| `frontend.min_gradient` | 20 | 选点梯度阈值 |
| `frontend.max_gn_iterations` | 15 | 前端 GN 迭代 |
| `frontend.outlier_photo_thresh` / `sigma_photo` | 20 / 8 | 外点剔除与光度噪声 |
| `kf.min_flow_px` / `min_rot_deg` / `min_visibility` | 25 / 6 / 0.6 | 关键帧判据 |
| `kf.exposure_force_frames` | 3 | 强制插入 KF 以更新仿射曝光参数 |
| `stereo.min_depth` / `max_depth` / `accept_err` | 0.4 / 30 / 14 | 极线搜索逆深度范围 |

### 后端 / 初始化

| 参数 | 默认 | 说明 |
|------|------|------|
| `backend.window_size` | 8 | 滑窗 KF 数 |
| `backend.min_obs_per_landmark` | 3 | 低于此观测数的点不进 BA |
| `backend.huber_delta` | 10 | 光度残差 Huber 核 |
| `backend.max_iterations` / `num_threads` | 8 / 4 | Ceres 求解配置 |
| `init.still_gyro_thresh` | 0.05 rad/s | 静止检测阈值 |
| `init.bootstrap_min_kfs` | 30 | essential 内点下限 |
| `init.delay_marg_kfs` | 8 | 对齐成功前延迟边缘化的 KF 数（尺度收敛前不撕裂先验） |

## Retail_Street 端到端实测（2026-11-30，v1 首次真数据回放）

回放口径：`Retail_Street` bag（1355 帧 640×512 rgb8 @10Hz + 27447 条 IMU @200Hz，
header stamp 为 livox epoch，与参考轨迹一致）；图像已预缩放，`scale=0.5` 与
bag 自带 `camera_pinhole.yaml`（fx=1293.57@1280 → 646.78@640）自洽，
**必须禁用 `calib.camera_intrinsic_yaml` overlay**（那是另一台相机的标定）。
参考轨迹：`/home/ywj/slam_data/pcd/retail_street_superlio_poses.txt`（同 bag Super-LIO 输出，1317 帧）。

结果（TUM 1200 帧 vs ref，t_max_diff=0.05，Umeyama）：

| 指标 | align+scale | align only |
|------|------------|------------|
| APE RMSE | 8.27 m | 10.99 m |
| APE median | 7.21 m | 8.01 m |
| RPE trans RMSE | 0.197 m | — |
| 路径长度 ref/est | 67.0 / 42.6 m | — |
| 尺度 | 0.371 | — |

链路验证结论：bootstrap → VO 跟踪 → 关键帧 → 滑窗 BA → 边缘化 → TUM 落盘
全链路在真数据上跑通（无崩溃、TUM 1200 帧落盘），初始化（essential + 三角化）
与后端求解均正常触发。但精度尚不可用，主要瓶颈：

1. **帧间跟踪失败率 ~85%**（track_fail 1160/1355，全程仅 7 个 KF、6 次后端求解），
   路径长度只有参考的 64%，跟踪一断就靠惯性漂移。
2. 本次修复的三个真数据暴露缺陷（均已修 + 加回归测试）：
   - 前端 GN 梯度白化失配（雅可比乘了 1/σ 而残差没有，步长放大 8 倍 →
     仿射 b 参数每步撞钳位、位姿发散）——`direct_tracker.cpp`，合成收敛测试
     `test_direct_tracker` 兜底；
   - 金字塔采样坐标未按层缩放（uv 是全分辨率口径，粗层全出界）；
   - bootstrap 锚定帧金字塔误用当前帧图像（host_color 光度错位）。
3. 待办：跟踪失败率压降（初始引导、外点阈值按噪声自标定）、VO→VIO 对齐
   触发（本次全程未进 kVio）、尺度估计（0.37 偏离）。

### 迭代 3 后（2026-11-30，同口径全量回放）

| 指标 | 迭代 3 | v1 |
|------|--------|-----|
| APE RMSE（align+scale） | 9.15 m | 8.27 m |
| track_fail | 1200/1352 (89%) | 1160/1355 (85%) |
| KF 数 / 后端求解 | 30 / 29 | 7 / 6 |
| VO→VIO 对齐 | **成功（scale=0.173，全程保持）** | 从未触发 |

结构性质变：修复跟踪器 host 图案采样坐标 bug（host≠latest 时采错图案，首帧
err 330→92）、旋转主导 bootstrap 激励门、连续失败重置回路、边缘化两处崩溃、
aligner 退化尺度下限后，**vio_aligner 首次端到端触发并全程保持 kVio**。
但精度未改善：跟踪失败率仍是第一瓶颈（err 水平 90-230，深度/曝光质量待查）。
bootstrap 单窗口 IMU 定尺度经实测证明物理不可行（匀速段 Δp≈v0T 残差恒零），
尺度由对齐器多窗口闭式解负责。详见 super_livo_visual_c/ITERATION_LOG.md 迭代 3。

该历史阶段记录为 8 套件 / 30 用例；当前测试状态见文首“构建”和 Iteration 33–34，
不再沿用“全部通过”的旧结论。

### 迭代 15 后（2026-12-04，同口径全量回放，2 连跑确定性通过）

| 指标 | 迭代 15 | 迭代 3 |
|------|---------|--------|
| APE RMSE（align+scale） | **6.363 m** | 9.15 m |
| track_ok / track_fail | 646 / 600 | 152 / 1200 |
| KF 数 | 58 | 30 |
| RPE trans d0.5 / rot d0.5 | 0.323 m / 1.021° | — |
| 对齐 scale | 0.3615 | 0.173 |
| 对齐保持 | 全程 kVio | 全程 kVio |

本迭代三项修复（详见 ITERATION_LOG.md Iteration 15）：

1. **非法投影观测预过滤**：BA 中 z≤0/出界观测产生零雅可比伪残差（O(1e4)）
   污染 trust region、压制速度/尺度更新 → 预过滤后 APE 8.73→6.32。
2. **IMU 缓冲 keep_sec 裁剪致因子 miss**：VIO 滑窗 KF 跨度在死推/重建期可达
   40s+，keep<滑窗跨度时老 KF 的 IMU 段被裁 → IMU 因子样本缺失、传播漂移。
   现全保留（~0.8MB），`[imu-cost] miss=0`。
3. **重力方向约束证伪回退**：陀螺传播参照本身偏 8.78°（pair 级 IMU 残差是
   自由解的 2.5 倍），约束钉死错误方向导致速度崩坏 → 已回退，保留 δ 诊断
   日志；参照精度 <2° 验证前不启用。

遗留（下一迭代入口）：①对齐平移激励门控——真值静止段启动 VIO 注入假速度
1.29 m/s → [0,10) 假位移 7.55m、全局尺度膨胀 2.8×（scale 0.36）；
②陀螺传播参照 8.78° 误差溯源；③[50,70)/[100,125) 累积漂移 8-9m。

## 已知风险与限制

1. **外参 `T_imu_cam` 默认单位阵**：Retail 数据集相机与 IMU 近似同刚性，
   实机部署必须标定，否则尺度/重力对齐与 BA 一致性都会退化。
2. **初始化需要激励**：`vio_aligner` 要求非匀加速运动（匀加速下尺度不可观），
   起步段请保证平移加减速 + 旋转；静止段过短会导致 bootstrap 失败重试。
3. **光照/曝光突变**：光度直接法对全局曝光变化敏感，仿射 a/b 依靠关键帧
   联合估计吸收慢变；剧烈闪光仍可能引起跟踪漂移。
4. **纯旋转/低视差段**：无平移视差时逆深度不可初始化，依赖延迟边缘化
   与 IMU 预积分撑住尺度。
5. **IMU 预积分 bias 一阶修正**：|Δb| 较大时由滑窗触发重积分兜底，
   长时间强机动下注意 bias 漂移。
6. **回环/全局 BA 不在范围内**；可选的 Super-LIO 直接重投影桥接见上文，
   当前因无稳定净收益而默认关闭。独立 VIO 的精度仍受跟踪失败和局部运动误差限制。
