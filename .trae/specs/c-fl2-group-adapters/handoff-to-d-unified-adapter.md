# C 分组适配交接：D 方案统一对接所需记录与数据

日期：2026-12-06  
状态：C 侧代码与诊断已停止修改；交由 D 方案统一调整宿主/对接方式。  
适用规格：`.trae/specs/c-fl2-group-adapters/spec.md`、`tasks.md`。

## 1. 本次交接的边界

本轮在 C 目录新增了独立适配包：

```text
solution_c_high_precision_vio/super_livo_visual_c_split_bridge/
```

没有编辑 D 的共享 `visual_factor_adapters`、A/B 目录、Super-LIO 子模块或
FL2 fork，也没有提交代码或回退其他 agent 的未提交改动。

当前结论必须分开看：

1. C 的坐标转换、门控、FL2 pose-6 更新器及四组脚本已经实现，新增单元测试通过。
2. Super-LIO 的合成因子链路已经实际触发过 `applied`，但真实 bag 没有导出有效 C 因子。
3. FL2+C 节点仍在首帧 LIO 数值阶段段错误，尚未跑到 C 的帧/因子 hook；
   因此 `fl2_c` 的真实宿主消费不能记为通过，也不能用 D 的 `fl2_lio_node` 替代。
4. 所有 `published/applied` 只证明消息或状态更新链路，不证明精度提升。

停止继续修改后，C 包保留为可复现实验材料，不要求 D 原样接受其中的宿主实现。

## 2. 可直接复用的内容

### 2.1 C 侧算法与转换

- `src/c_factor_exporter.cpp`：订阅 LioFrame、图像、IMU，调用 C pipeline，
  将 host-ray 观测转换为 `VisualFactor`。
- `include/super_livo_visual_c_split_bridge/c_factor_conversion.hpp`：
  用宿主在 `obs.host_stamp` 的 T_wb/T_bc 将 C 射线和深度固定到宿主世界。
- `include/super_livo_visual_c_split_bridge/fl2_pose6_updater.hpp`：
  无 ROS 依赖的 FL2 pose-6 更新、门控、sequence 去重和协方差更新。
- `tests/test_c_factor_conversion.cpp`：4 项测试。
- `tests/test_pose6_updater.cpp`：6 项测试，含重复 sequence 幂等和非 pose 状态不变。
- `scripts/probe_live_factor.py`：用真实 LioFrame 生成有界合成重投影因子。
- `scripts/run_group.sh`、`run_matrix.sh`：四组顺序运行、独立 domain、
  CPU 限制、只清理本脚本 PID、配置哈希和 summary。
- `scripts/summarize_group.py`、`summarize_matrix.py`：机器可读统计；
  缺失计数为 `null`，不伪填 0。

### 2.2 当前可执行入口

```text
c_factor_exporter
super_c_lio_node
fl2_c_lio_node（当前首帧崩溃，不可视为可用）
fl2_c_lio_node_asan（诊断构建，未完成首帧 ASAN 定位）
```

D 统一对接时，可以只复用消息定义、C exporter 和数学代码，不必保留
C 包中的两个 LIO main。

### 2.3 当前话题

| 用途 | 默认/实验组话题 |
|---|---|
| FL2 LioFrame | `/lio/c_fl2/frame` |
| Super-LIO LioFrame | `/lio/superlio/frame` |
| C VisualFactor | `/lio/c/visual_factor` |
| 图像 | `/left_camera/image` |
| IMU | `/livox/imu` |
| FL2 图像切刻时间 relay | `/lio/fl2/image_time` |
| Super-VIO 图像切刻时间 relay | `/lio/supervio/image_time` |

LioFrame 和 VisualFactor 当前使用 best-effort；图像订阅也是 best-effort，
IMU 使用 `SensorDataQoS`。统一对接时应把实际 QoS 写入 manifest，避免
“LIO 有帧但 C/VIO 没收到图像”的假故障。

## 3. D 侧必须先统一的数据语义

### 3.1 一帧 LioFrame 需要唯一、明确的状态时刻

当前消息同时存在：

```text
header.stamp
scan_beg_time
scan_end_time
image_time
state.odom.header.stamp
```

它们不一定相等。已经确认：

- FL2 的 `state.odom.header.stamp` 来自
  `LidarMeasures.last_lio_update_time`；`makeFl2LioFrame()` 也把它写入
  `header.stamp`。
- FL2 的 `scan_end_time` 来自 `LidarMeasures.lidar_frame_end_time`，
  可能是雷达扫描尾，晚于图像切刻。
- FL2 的 `image_time` 来自
  `LidarMeasures.measures.back().lio_time`，是 LIO 状态传播到的图像切刻。
- C exporter 当前用 `state.odom.header.stamp` 建立位姿历史，而不是
  `frameStamp()` 优先选择的 `scan_end_time`。这一点不要在统一字段时改回
  “一律使用 scan_end”。
- Super-LIO 当前桥的帧时刻使用 `OutputData::NavState::timestamp`，
  `scan_end_time` 也写成该值；它与 `ESKF::GetTime()`、
  `measures_.lidar.end_time` 不是同一个量。

建议 D 为每个宿主明确输出一个 `pose_time`（或等价的 `state_time`），并分别
保留 `image_cut_time`、`scan_end_time`、`imu_time` 和时钟偏移。必须保证：

1. `T_wi/T_wl` 与 `pose_time` 对应；
2. 因子新鲜度、重投影线性化和历史插值使用同一个时刻定义；
3. 图像切刻与雷达扫描尾不再被隐式混用；
4. 时钟重置、重复帧、乱序帧和 sequence 重启可识别。

### 3.2 C 快照与观测时间

C 当前时间口径：

```text
image_input_time = image.header.stamp + img_time_offset
snapshot.stamp    = 当前图像的 image_input_time
obs.stamp         = 当前观测图像时间
obs.host_stamp    = 该 landmark 的 host KF 图像时间
```

因此，除了当前帧位姿，还必须能在宿主历史中查询每个 `obs.host_stamp`
对应的位姿。只提供“最新一帧 LIO 位姿”不足以重建固定世界点。

C exporter 当前维护最多 600 帧的有界历史：

- 少于 2 帧：`no_history`；
- 快照超前最后宿主位姿 20 ms 以上：`future_snapshot`，拒绝且不放宽门限；
- host 观测落在相邻位姿区间之外：跳过该点，不钳制、不外推；
- 时间倒退：清空历史并计 `resets`；
- 同一时间戳重复：计 `duplicate_frame`。

### 3.3 `future_snapshot` 需要 D 提供逐帧时间证据

正式 Super-C 矩阵中，真实 C 只有 2 个快照，均为：

```text
snapshot.stamp=1590195492.7449412, result=future_snapshot, history_size=157
snapshot.stamp=1590195493.1449068, result=future_snapshot, history_size=161
```

另一次运行记录到超前约 `346.088 ms`。这不是“没有因子订阅者”，而是
C 快照时间晚于 exporter 当时收到的最后宿主位姿。

D 统一对接时请提供同一时刻的以下原始值，才能判断是 Super 状态时间戳、
图像 offset、帧发布延迟还是时钟域不一致：

```text
image.header.stamp
img_time_offset
snapshot.stamp
frame.sequence
frame.header.stamp
frame.state.odom.header.stamp
frame.scan_end_time
frame.image_time（若有）
ESKF GetTime()
measures_.lidar.end_time
IMU 最后时刻
C 收到图像/发出快照的单调墙钟时间
LIO 发出帧的单调墙钟时间
```

在没有这些证据前，不应通过把 20 ms 门限放大到几百毫秒来制造“有效因子”。

### 3.4 body 帧和外参不能只改标签

定义：

```text
p_i = R_il * p_l + t_il
T_il = [ R_il t_il; 0 0 0 1 ]
T_wl = T_wi * T_il
T_lc = T_il^-1 * T_ic
```

当前 C 实验组采用：

| 组 | 宿主更新状态 | factor.body_frame | C 使用的 T_bc |
|---|---|---|---|
| FL2+C | T_wi | `imu` | `T_ic` |
| Super-LIO+C | 当前桥按 T_wl 使用 | `lidar` | `T_il^-1 * T_ic` |

如果 D 要统一成 `imu`，必须同时满足：

1. 宿主实际 ESKF 更新的是 T_wi，而不是只把消息标签改成 `imu`；
2. 因子使用 `T_ic`；
3. 宿主内部重投影和外参杆臂也使用同一 T_wi/T_ic；
4. LioFrame 的 `state.odom`、`lidar_pose` 和 `extrinsic_il` 与之一致。

当前已核对的外参如下。

`T_imu_cam`，行优先：

```text
[ 0.006102, -0.006154,  0.999962, 0.067370
 -0.999863,  0.015380,  0.006196, 0.041242
 -0.015417, -0.999863, -0.006060, 0.076422
  0,         0,         0,        1       ]
```

`T_il` 的平移和旋转来源为 `lio.extrinsic.lidar_imu`：

```text
t_il = [0.04165, 0.02326, -0.0284]
R_il = I
```

C 配置和 `split.T_il` 已统一为标准 4×4 行优先。C exporter 也兼容
12 项 `[t(3), R row-major(9)]`。Super-C 曾因 16 项被误读而拒绝全部帧，
修复后正式矩阵 `invalid_frame=0`。

相机 scale=0.5 时：

```text
fx=646.78472, fy=646.65775
cx=313.456795, cy=261.399612
distortion=[-0.076160, 0.123001, -0.00113, 0.000251]
```

D 应导出每个进程实际生效的内参、畸变、scale 和 T_il/T_ic，而不是只记录
YAML 路径。

### 3.5 米制深度是真实 C 因子的另一个阻塞点

当前 `makeHostRayFactor()` 仍要求：

```text
snapshot.tracking_valid
snapshot.scale_valid
每个观测的 in.scale_valid && in.depth_valid && in.rho > 0
```

并使用 C 的 `bearing/rho` 生成 `point_w`。

迭代 35 已记录：在同一批早期健康序列中，C 的逆深度约 1.15 m，而 LIO
多视图几何约 10.8 m；把 C 深度放到 LIO 位姿下会产生约 150–190 px 的
投影误差。因此不能把 C 未经验证的尺度直接当作宿主米制深度。

C 既有 bridge 已增加 `depth_source=lio_scan` 和
`lio_depth_history.hpp`，但这套外部深度替换尚未接入本轮的
`c_factor_exporter.cpp`。D 统一对接时需要明确：

1. 深度由 C 从宿主扫描/地图生成，还是由 D 随因子输入提供；
2. 使用哪一帧扫描、扫描时间窗口和哪个相机位姿做 z-buffer；
3. 点云是去畸变机体系还是世界系，是否带逐点时间；
4. 外部米制深度有效时，是否还应要求 C 的 `scale_valid/rho`；
5. 深度 miss 必须显式 `depth_valid=false`，不得回退到 VIO 深度。

当前 Super 输出的 `world_pc` 与 FL2 的 `_pv_list/feats_down_*` 能力不同，
不能仅靠统一的 `map_mode=cloud-proxy` 就假定两者都能提供同样质量的深度。

### 3.6 因子计数口径

`VisualFactor` 当前主要字段：

```text
sequence, source, stamp, kind, body_frame
pose_wb, pose_bc, fx, fy, cx, cy
quality, max_age_s, min_observations
observations[]:
  point_id, stamp, host_stamp, point_w, point_host, u, v,
  variance, weight, valid
h[36], b[6], factor_convention（6D pose 使用）
```

重投影因子由宿主在每次状态迭代中重线性化，不直接使用消息里的固定
`pose_wb` 作为更新量。

注意两个“观测数”口径不同：

- C exporter 的 `split.min_observations=8` 统计有效三维点/观测数；
- 宿主重投影门控的 `min_observations` 统计残差行，通常每个点 2 行。

C 的 `quality<0` 表示“未评估”，当前转为中性权重 1；显式 `quality=0`
拒绝。不要把未评估质量当成零置信度。

Super-LIO 每帧会调用两次 `ExternalObserve()`。统计和 sequence 去重必须
保证同一帧的重复回调不会被算成两次真实更新；未来因子可以保留重试，
过期、非法 body、NaN 和已完成尝试的 sequence 不应反复消费。

## 4. FL2 对接需要 D 明确的注入点和状态所有权

C 当前实现是 deferred post-LIO、pose-6 only：

```text
state_update=pose6-only
timing=deferred-post-lio
map_effect=next-frame-no-map-rewrite
```

代码在 `LIVMapper::lio_update_hook` 中：

- 读取 `LidarMeasures.last_lio_update_time`；
- 调用 `applyFl2Pose6Factor()`；
- 只写 `_state.rot_end/pos_end` 和 19×19 `_state.cov`；
- 可选更新 `latest_ekf_state/latest_ekf_time/state_update_flg`，
  为高频 IMU 前向链播种；
- 不重写当前体素地图，不更新速度、bias、重力、曝光数值，
  也不改变已经发布的原始里程计历史；
- raw/corrected 位姿只写独立 CSV。

这里还有一个待 D 统一的时刻问题：D 的 B 路径在新鲜度判断和重投影时使用
`LidarMeasures.measures.back().lio_time` 作为 `image_stamp`，而 C 的
pose-6 宿主使用 `last_lio_update_time`。两者在图像切刻与扫描尾不同的
数据包中可能不等价。统一接口应直接向因子回调提供“当前图像切刻状态时刻”，
以及单独的“地图/扫描更新完成时刻”。

D 需要决定并文档化：

1. 因子在 ESKF 19 维更新前、更新中，还是地图更新后注入；
2. 是否允许更新速度/bias/重力/曝光及其交叉协方差；
3. 当前帧地图和点方差是否需要随修正重算；
4. 下一帧 `state_propagat`、IMU 前向链和图像调度以哪个状态为锚；
5. 原始 odom 与 corrected odom 的 topic/CSV 语义；
6. 19×19 与 Super-LIO 18×18 协方差不能共用未经转换的索引。

在这些语义统一前，不应把 pose-6 后置修正称为与原 FL2 光度 19D 更新等价。

## 5. 已完成的验证与结果

### 5.1 构建和测试

已记录通过：

```text
新增 C 测试：test_c_factor_conversion 4/4
             test_fl2_pose6_updater 6/6
C 既有 10 个套件：31 用例通过
D test_split_types：通过
```

既有 `test_init_aligner.RecoversScaleGravityBias` 仍失败，属于已知旧问题，
不计入本轮通过数。

最后一次 C 包 Release 构建退出码为 0。最后一次构建主要调整 CMake 链接和
诊断目标；最终构建后未重新运行完整 test 命令，因此严格口径是：
“测试曾在对应源码版本通过，最后一次构建成功”。

构建命令记录：

```bash
cd /home/ywj/git/Super-LIVO
taskset -c 10,11 colcon build \
  --base-paths solution_c_high_precision_vio \
  --packages-select super_livo_visual_c_split_bridge \
  --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DC_SPLIT_ASAN=ON
```

实际诊断构建脚本曾放在：

```text
/home/ywj/slam_data/output/c_high_precision_vio/tools/c_build_split_bridge.sh
```

这些输出目录脚本不属于仓库交付文件。

### 5.2 四组矩阵

数据：

```text
bag=/home/ywj/slam_data/livo_bag/banner4_one_ros2
img_time_offset=-205899321.184253
rate=1.0
```

矩阵结果：

| group | runner rc | 节点退出 | LIO 帧 | VIO processed | C published | host applied |
|---|---:|---|---:|---:|---:|---:|
| `fl2_vio` | 0 | not collected | 226 | 155 | null | null |
| `fl2_c` | 0 | lio=245 (SIGSEGV) | null | null | 0 | null |
| `super_vio` | 0 | super_lio=137, vio=137 | 260 | 17 | null | 0（无 C 宿主语义） |
| `super_c` | 0 | super_lio=137 | 261 | null | 0 | 0 |

补充：

- `fl2_vio`：`vio_no_pose=36`、`no_points=0`、`bad_image=0`。
- `super_vio`：`no_pose/no_points/bad_image=0`；只处理 17 帧，不能与
  `fl2_vio` 的 155 帧直接做精度或性能排名。
- `super_c`：`external_calls=522`、`disabled=0`、`empty=522`，
  说明 `ExternalObserve()` 被调用且注入开关已打开，但 mailbox 没有因子。
- `137` 多为脚本收尾 SIGKILL；`245` 对应 shell 报告的段错误。
  runner 的 `returncode=0` 不代表节点正常退出。

汇总 JSON：

```text
/home/ywj/slam_data/output/c_high_precision_vio/experiments/
  group_matrix_20261206/<group>/summary.json
```

原始运行目录曾为：

```text
/tmp/c_group_matrix_final_1206/<group>/
```

归档目录主要包含 summary、trace 和 overrides，不一定包含完整节点日志。
若 `/tmp` 已清理，需要按第 7 节重跑以获取完整日志。

### 5.3 Super-LIO 合成因子证据

在 `/tmp/c_super_factor_real` 的实时 LioFrame 探针中：

```text
sequence=9501
applied=1
rows=16
重复发布只增加 duplicate
```

这证明 Super-LIO 的订阅、坐标/外参检查、更新回调和 sequence 去重至少对
合成因子可工作。合成点由当前宿主位姿和单位 `pose_bc` 生成，不证明真实
相机外参、真实深度或精度。

真实 bag 的 Super-C 结果仍是 `published=0/applied=0`，不能引用上述合成
结果声称“真实视觉闭环已通过”。

### 5.4 FL2 崩溃的精确记录

正式矩阵中，C 节点在首帧 `VoxelMapManager::StateEstimation` 段错误，
未进入 `lio_update_hook`，所以：

```text
lio_last_frame=null
fl2_host_trace.csv 只有表头或为空
fl2_corrected.tum 没有有效数据行
```

`host_enabled=false` 也会崩溃；更早还验证过 `frame_enabled=false`
同样不能消除。因此不能把原因归结为 C 因子订阅、trace 文件或
`makeFl2LioFrame()` 发布。

2026-12-06 的 1× 补充复跑：

```text
/tmp/c_fl2_recheck_c_1207/lio.log
/tmp/c_fl2_recheck_d_1207/lio.log
```

C 节点首帧数值：

```text
Raw feature num: 10887
downsampled feature num: 8403
effective feature num: 2824
average residual: 0.0153892
随后 SIGSEGV
```

D 的 `fl2_lio_node` 在同一首帧可完成 5 次迭代和
`[ LIO ] Update Voxel Map`，随后持续输出多帧。D 节点在运行后段/收尾也
出现过段错误，需与 C 的“首帧第一次 StateEstimation 即崩”分开处理。

gdb 曾给出：

```text
__libc_free(mem=0x131)
VoxelMapManager::StateEstimation(StatesGroup&)
LIVMapper::handleLIO()
LIVMapper::run(...)
main
```

尚未证明是 `feats_down_size_` 与 `feats_down_body_->size()` 不一致、
vector 越界、OpenMP 数据竞争、ABI/类布局不一致，还是更早的堆破坏。
不要再用“点数翻倍”单独解释：正式快速回放曾见 21363 个原始点，而 1×
复跑已经是与 D 相同的 10887 个点，仍然崩溃。

为避免修改 fork，最后在 `/tmp` 准备过带尺寸检查、`_GLIBCXX_ASSERTIONS`
和 ASAN 的 `voxel_map.cpp` 诊断副本：

```text
/tmp/c_voxel_diag/voxel_map_diag.cpp
/tmp/c_voxel_diag/fl2_c_lio_node_diag
/home/ywj/slam_data/output/c_high_precision_vio/tools/c_build_voxel_diag.py
```

该诊断二进制已链接成功，但在用户要求停止前尚未实际回放，因此没有
诊断结论。D 若继续排查，可以使用或丢弃这些 `/tmp` 文件；它们不属于仓库改动。

## 6. 请 D 统一提供/落盘的数据

### P0：时间与帧对齐

每个 LIO 节点输出一份逐帧 CSV 或结构化日志，至少包含：

```text
sequence, source, wall_recv_time, wall_pub_time
header_stamp, state_odom_stamp
scan_beg_time, scan_end_time, image_cut_time
eskf_time, measures_lidar_end_time, last_imu_time
T_wi_translation, T_wi_quaternion
T_wl_translation, T_wl_quaternion
T_il, body_frame, covariance_dim, state_kind
```

C exporter 另输出：

```text
image_raw_stamp, image_offset, snapshot_stamp
snapshot_seq, tracking_valid, scale_valid
observation_count, valid_depth_count
host_history_front/back, host_history_size
reject_reason, dt_snapshot_minus_host_back
```

目标是让 `future_snapshot`、`stale` 和错误 host 插值可以逐帧归因。

### P0：统一宿主回调与状态写入契约

D 侧统一入口请明确提供：

```text
当前状态对应的 pose_time / image_cut_time
T_wi 与 T_wl 的明确选择
T_il/T_ic 实际值
协方差维度和误差状态顺序
允许写入的状态字段
地图/点方差是否需要同步更新
原始/修正轨迹的发布时刻和 topic
```

若 D 继续保留 FL2 直连 `LIVMapper` 的方式，请同时给出受支持的
编译/链接方式、依赖工作区顺序和首帧崩溃的统一排查结论。C 侧不建议继续
通过复制 main、调整构造顺序或添加临时参数来“碰”稳定性。

### P0：深度来源与有效性

请明确并记录：

```text
depth_source = vio | lio_scan | lio_map | none
depth_valid
depth_stamp / scan_stamp
depth_range / depth_variance
world_cloud 或 body_cloud 的 frame_id、逐点时间和 T_il
```

若使用外部米制深度，请避免再被 C 的 `scale_valid` 门控无条件拦截；
若深度不可用，应输出 `metric_depth_unavailable` 等具体原因，而不是
静默回退到未验证的 VIO 深度。

### P1：因子全链路 trace

每个 factor sequence 至少记录：

```text
receive_wall_time, factor_stamp, source, body_frame
host_pose_time, image_cut_time, age_s
observation_count, residual_rows
result = future_wait | stale | duplicate | filtered | rejected | applied
reject_reason
update_norm_rot_deg, update_norm_trans_m
T_before, T_after
covariance_finite, covariance_symmetric
```

`published`、`received`、`accepted`、`applied` 分开计数；
Super 每帧两次 `ExternalObserve()` 不应产生重复更新或误导性的两次消费。

### P1：实际运行环境

每组 manifest 保存：

```text
ROS_DOMAIN_ID, RMW_IMPLEMENTATION, ROS_LOCALHOST_ONLY
FASTDDS_BUILTIN_TRANSPORTS
CPU_SET, bag path, bag metadata hash, rate, start offset, play seconds
image/lidar/imu/frame/factor QoS
实际参数文件及优先级
每个节点的 PID、wait 退出码和信号
代码 HEAD 与工作树 diff/source hash
```

运行结束以 `node_status.tsv` 和实际日志判断节点是否存活，不能只看
`ros2 bag play` 或 runner 的返回码。

### P2：精度与性能数据（只有在真实因子可用后）

若后续要比较精度，请使用同一完整序列、同一参考轨迹和同一对齐规则，
分别保存：

```text
raw LIO trajectory
corrected trajectory
C independent VIO trajectory（只作诊断，不做 Sim3 冒充）
因子发布/接受/应用时间
单帧 LIO、C pipeline、因子构建和宿主更新耗时
CPU、内存、丢帧和断流计数
```

合成探针、短 bag 冒烟和真实因子闭环必须分表报告，不能混合成精度结论。

## 7. 可复现命令

以下命令仅记录当前 C 包用法；D 调整后应以 D 的统一入口为准。

```bash
cd /home/ywj/git/Super-LIVO
PKG=solution_c_high_precision_vio/super_livo_visual_c_split_bridge

# 展开四组命令
OUT_ROOT=/tmp/c_matrix_dry DRY_RUN=1 bash "$PKG/scripts/run_matrix.sh"

# 单组 Super-C；使用新的 domain，避免与其他实验冲突
OUT=/tmp/c_super_c_replay \
ROS_DOMAIN_ID=161 CPU_SET=8,9 PLAY_SECONDS=35 RATE=1.0 INJECT=true \
  bash "$PKG/scripts/run_group.sh" super_c

# FL2-C（当前预期仍可能首帧崩溃）
OUT=/tmp/c_fl2_c_replay \
ROS_DOMAIN_ID=162 CPU_SET=10,11 PLAY_SECONDS=35 RATE=1.0 INJECT=true \
  bash "$PKG/scripts/run_group.sh" fl2_c
```

source 顺序由脚本处理：ROS Humble、可选 `~/fastlivo2_ws`、主工作区、
可选 `~/git/3d_dog_navi_ros2`、D 工作区、第三方 Super-LIO、C 工作区。

参数覆盖的注意事项：Humble 实测后加载的 params-file 可能覆盖先前的
命令行 `-p`。当前脚本将最终差异写入 `*_overrides.yaml` 并最后加载；
D 统一启动方式也应保留“实际生效参数”的 dump。

## 8. 当前文件状态

截至停止修改时，本任务相关的仓库状态为：

```text
 M solution_c_high_precision_vio/super_livo_visual_c/ITERATION_LOG.md
?? .trae/specs/c-fl2-group-adapters/
?? solution_c_high_precision_vio/super_livo_visual_c_split_bridge/
```

`ITERATION_LOG.md` 的追加内容包含本轮迭代记录；该文件本身已有其他历史内容，
交付时不要整文件回退或覆盖。没有暂存、提交或清理其他 agent 的改动。

本文档只用于交接。D 完成统一对接后，应重新跑真实 bag，并以新的逐帧时间、
深度和宿主 trace 更新 `tasks.md`；在新证据出现前，Task 4 保持 blocked，
Super-C 保持“合成链路通过、真实因子未导出/未应用”的口径。
