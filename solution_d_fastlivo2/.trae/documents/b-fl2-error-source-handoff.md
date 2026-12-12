# B × FAST-LIVO2 前后端组合与误差来源排查 - 交接记录

日期：2026-12-06  
状态：**已停止算法/对接修改，等待在 D 方案下统一接口**  
调试记录：`/home/ywj/git/Super-LIVO/debug-b-fl2-error-source.md`  
本轮证据：`/home/ywj/slam_data/output/trae-debug/b-fl2-error-source/`

## 1. 任务定义

用户选择的是“定位前后端 2×2”，不是此前的 Super-LIO × A/B/C 冒烟矩阵。目标组合为：

| 组 | LIO/主干 | 视觉更新 | 预期评价 |
|---|---|---|---|
| FF | FL2 LIO | FL2 光度 VIO | 原生/拆分 FL2 基线，必须区分原生同进程与 split 级联 |
| FB | FL2 LIO | B 固定世界点重投影约束 | B 前端 + FL2 状态更新 |
| SF | Super-LIO | FL2 光度 VIO | FL2 VIO + Super-LIO 状态/修正 |
| SB | Super-LIO | B 重投影约束 | 现有 Super-LIO ESKF + B 闭环 |

另需 `F0`（FL2 LIO-only）和 `S0`（Super-LIO LIO-only）作为视觉关闭对照。

**本轮没有得到四组可比较的 ATE/RPE，也没有证明哪一种算法更准确。** 已完成的是接口梳理、部分适配、单元测试和 F0/FF 链路冒烟。FB/SF/SB 的新实现尚未进行真实 bag 验证。

## 2. 不能混淆的后端边界

1. B 当前没有独立的第二套定位 EKF/滑窗。B 前端产生 2D-3D 重投影残差，原后端是 Super-LIO 的 18 维 ESKF；见 `solution_b_tight_coupled/README.md`。
2. FL2 的状态是 19 维：
   - 误差槽 `0..2`：旋转；
   - `3..5`：位置；
   - `6`：曝光时间；
   - `7..9`：速度；
   - `10..12`：陀螺零偏；
   - `13..15`：加速度计零偏；
   - `16..18`：重力。
3. FL2 原生 VIO 与 LIO 共享 `_state`、`state_propagat`、协方差和体素/视觉地图。当前 `fl2_vio_node` 是独立进程中的另一份状态，默认只从 `LioFrame` 设置位姿，外部 LIO 的速度、bias、重力和协方差不会完整复制。因此 split FF 不是原生 FL2 的等价闭环。
4. 通用 `VisualFactor` 的 Super-LIO 注入已经存在；FL2 通用因子更新原本不存在。本轮新增的 FL2/B 更新只是**LIO 后、位姿 6 维的一次顺序信息更新**，不等价于原生 FL2 的完整 19 维光度迭代，也不等价于 Super-LIO 的同帧 LiDAR+视觉联合迭代。

## 3. 本轮在 D 内已做的代码修改

以下均为未提交修改；没有 git commit。

### 3.1 `ws_src/fast_livo_split/include/fast_livo_split/factor_adapter.hpp`

新增：

- `lidarFactorToImu(T_il, factor)`
  - 仅接受 `body_frame=="lidar"` 的固定世界点因子；
  - `T_wi=T_wl*T_il^-1`；
  - `T_ic=T_il*T_lc`；
  - 世界点、像素和观测 id 不变。
- `poseInformationUpdate<N>(P0,H6,b6,dx,P1)`
  - 顺序 LIO 后验更新，先验均值视为当前状态，因此 `dx_prior=0`；
  - `Y=P0^-1`，仅在左上角 `6×6` 加 `H6`；
  - `dx=P1*[b6,0...]`；
  - 对先验协方差做对称化和 LDLT 正定性检查；
  - 不做迭代重线性化、IMU 传播或 `state_propagat` 先验残差项。

### 3.2 `ws_src/fast_livo_split/src/fl2_lio_node.cpp`

新增参数：

- `split.fl2_b_inject`，默认 `false`；
- `split.factor_topic`；
- `split.only_source`，默认 `b-world-points`；
- `split.max_factor_age_s`，默认 `0.20`；
- `split.factor_trace_csv`。

新增行为：

- 在 `lio_update_hook` 中、发布 `LioFrame` 前消费最新 B 因子；
- 将因子从 LiDAR 口径转 IMU；
- 用当前 `_state` 重投影并执行上述 6 维顺序更新；
- 更新后写回 `_state`、`_state.cov` 和 `state_propagat`；
- 发布 `/lio/fl2/b_odom`，内容为 B 更新后的 `T_wi`；
- trace 字段：`host_stamp,image_stamp,sequence,source,result,rows,dr,dp,dt_image_ms`；
- 节流统计增加 B received/applied/rejected/stale/duplicate。

已知限制：

- 最新因子邮箱 + 序列号去重，stale/rejected 后也会标记该序列已消费，不重试；
- 只使用一个最新因子，不保证逐帧一一对应；
- `host_stamp` 使用 `last_lio_update_time`，新鲜度比较却使用 `image_stamp=measures.back().lio_time`，最终更新施加在 `host_stamp` 的状态上。**图像时刻、观测锚点时刻和 LIO 状态时刻仍需统一。**
- 没有实现 B 与 LiDAR 在同一 ESKF 迭代内联合求解。

### 3.3 `ws_src/fast_livo_split/src/fl2_vio_node.cpp`

新增：

- 发布 `VisualFactor`，`source="fl2-vio-pose"`；
- `stamp=image_time`，`body_frame="imu"`；
- `T_delta=T_vio*T_ref^-1`，其中 `T_ref` 是该图像匹配到的 LIO 位姿；
- `factor_convention="T_target=T_delta*T_current"`；
- 对角信息矩阵，默认 `sigma_rot=0.02 rad`、`sigma_pos=0.10 m`；
- 仅在 `vio_manager->total_points>0` 时发布；
- 增加每次 `dr/dp/points` 的节流日志。

重要限制：

- 上述 sigma 是实验初值，没有经过噪声标定；
- `total_points>0` 不代表本次状态确实被接受/改变，零增量也可能被当成合法位姿因子；
- 尚未发布光度更新的有效行数、H 迹、误差下降、接受/拒绝状态；
- `T_delta` 是世界系左乘，因此对 `T_wi/T_wl` 都适用，不应再对平移施加杠杆臂转换。

### 3.4 `ws_src/super_livo_split_bridge/src/super_lio_split_bridge.cpp`

- 对 `source=="fl2-vio-pose"` 且 `T_target=T_delta*T_current` 的因子，允许 `body_frame` 与 Super-LIO 当前状态口径不同；
- 原因是世界左乘修正不依赖 body 外参；
- 仍走原有 `UpdateObserve` 6D 位姿路径、source 过滤、freshness 和 sequence 去重；
- 没有修改 Super-LIO 主程序。

### 3.5 `launch/compose.launch.py`

- 新增 `fl2_params_file`、`fl2_camera_params_file`；
- 新增 `fl2_b_inject`；
- 新增 `super_state_pose_is` 并传给 bridge；
- `enable_fl2_vio` 不再要求 `lio_source=fl2`，因此 SF 可启动代理 VIO；
- `visual=b` 时强制不启动 FL2 VIO，FB 只运行 B 前端；
- FL2 LIO 节点接收 B 注入参数和 trace 路径；
- VIO 节点接收 factor topic；
- 校验：`fl2_b_inject=true` 只能用于 `lio_source=fl2 visual=b`；普通 `inject=true` 仍只允许 Super-LIO。

### 3.6 `ws_src/visual_factor_adapters/tests/test_adapters.cpp`

新增合成测试：

- 非单位 `T_il` 下 LiDAR→IMU 外参转换；
- 世界点保持不变；
- 正残差产生正位置修正；
- 速度槽不产生直接修正；
- 位置协方差下降；
- 非正定先验协方差拒绝。

最终已执行：

```text
test_split_types
test_visual_adapters
test_esKF_pose_adapter
test_eskf_update_direction
ALL_D_TESTS_PASSED
```

Release 构建成功。复跑脚本：

```bash
/home/ywj/slam_data/output/trae-debug/abc-combination/build_d.sh
/home/ywj/slam_data/output/trae-debug/abc-combination/test_d.sh
```

### 3.7 `scripts/record_trajectory.py`

修复了文件句柄命名冲突：`rclpy.Node` 已有只读 `handle` 属性，原 `self.handle` 会导致录制器启动即退出。现改为 `self.file_handle`。修复后 F0/FF 已能写出非空 TUM。

### 3.8 临时外部运行脚本

不在仓库产品代码中：

```text
/home/ywj/slam_data/output/trae-debug/b-fl2-error-source/run_matrix.sh
```

支持 `SEQ=retail`、`GROUPS='F0 FF FB SF SB'`、`SECONDS_PLAY`、`RATE`、`CPUS`、`ROS_DOMAIN_ID`，并尝试记录各来源 TUM。

注意：banner4 分支引用了 `$SOL/config/fastlivo2_banner4.yaml`，**该文件尚未创建，banner4 分支目前不可直接使用**。Retail 分支使用：

```text
/home/ywj/git/Super-LIVO/config/retail_fl2.yaml
/home/ywj/slam_data/livo_bag/Retail_Street/camera_pinhole.yaml
/home/ywj/git/Super-LIVO/config/retail_lio.yaml
```

### 3.9 已撤回的越界修改

曾临时在 FL2 fork 的 `LIVMapper.h/.cpp` 增加 Guard 诊断 hook，随后已完全撤回。`git diff` 对这两个文件为空。当前没有修改 A/B/C 或 Super-LIO 主程序。

## 4. 已采集的运行证据

### 4.1 F0/FF Retail 短段

bag：`/home/ywj/slam_data/livo_bag/Retail_Street`  
播放：约 30–60 s，1× 或 2×，CPU 4–7，独立 domain。

| 证据目录 | 条件 | 有效现象 |
|---|---|---|
| `runs/m1/F0` | 2×，40 s | LIO 实际可运行；最后 throttled 序号到 357，但大量 Guard；不能用“8 条 frame 日志”推算只有 8 帧 |
| `runs/m2/F0` | 1×，60 s | 11 条 throttled frame 日志、100 条 Guard skip 日志；录制器当时尚未修复，无有效 TUM |
| `runs/m3/F0` | 1×，30 s | 录制器句柄 bug，TUM 为 0 行；5 条 frame 日志、31 条 Guard 日志 |
| `runs/m4/F0` | 1×，30 s | `/aft_mapped_to_init` 与 `/aft_mapped_lidar_to_init` 各 23 个 pose；18 条 Guard 日志 |
| `runs/m4/FF` | 1×，30 s | `/aft_mapped_to_init` 15 个 pose；`/vio/odom_lidar` 为 0；没有 `[proxy-vio] processed=`；14 条 Guard 日志 |

FF 日志中反复出现：

```text
[proxy-vio] no matching LIO pose: reason=no_data
[proxy-vio] no matching LIO pose: reason=gap_too_large
```

LIO 单帧 `Current Total Time` 约 0.10–0.28 s（只取了少量样本），1× 下仍明显积压。Guard 中常见：

```text
lidar_gap=200/300/500 ms
imu_head_gap` 或 `imu_tail_gap` 超阈值
```

`lidar_gap` 的实现比较的是本处理包最后一个 LiDAR 帧头与上一处理包最后一个帧头。积压后一个包合并多个正常 10 Hz 帧时，也可能出现 200/300 ms；因此**不能直接把这些数值全部解释为传感器真实断帧**。需要离线对照原始 header、实际入队/合包数量和 Guard 前后状态。

### 4.2 当前不能用于精度结论的原因

1. FF 的 `fl2_lio_node` 和 `fl2_vio_node` 都创建 `/aft_mapped_to_init` 发布器。录制该 topic 会收到混合来源，不能当作单一轨迹。
2. 原生 FL2 与 split FL2 的输出语义不同：
   - `/aft_mapped_to_init`：LIO 的 IMU 位姿，且 `handleLIO()` 在 VIO 前发布；
   - `/aft_mapped_lidar_to_init`：LIO 后、VIO 前的 `T_wl`；
   - `/vio/odom_lidar`：原生 FL2 VIO 后的 `T_wl`；
   - 代理 `fl2_vio_node` 另发 `/aft_mapped_to_init`，戳为 `image_time`，child 为 `imu`。
3. Super-LIO：
   - `data.state`/bridge 内部按配置解释为 `T_wl` 或 `T_wi`；
   - `/lio/odom` 是 `base_link/odom_robo` 口径，不是直接的 `T_wi`；
   - `/lio/imu/odom` 才是当前 IMU 状态轨迹候选；
   - B 自己的 `/super_livo_visual_b/odom` 是 `T_wl`。
4. 本轮没有统一时间偏移、body 变换、SE3/Umeyama 对齐和 RPE 计算，不能直接比较这些 TUM。
5. Guard、播放积压和图像等待会造成非均匀时间覆盖；短段轨迹的起止时间不同，不能比较终点差。

## 5. 已有可复用的离线材料

### 5.1 帧间投影误差

`debug-frame-projection-error.md` 已在 Bright 上得到：

- 统一时间偏移、畸变和共同外参不是该数据上的主要误差源；
- 10 Hz 后验位姿插值与帧间姿态修正噪声可解释大部分帧间投影误差；
- 200 Hz 位姿可改善部分帧，但不能消除全部误差。

该结论限于 Bright 的帧间投影，不能直接外推为 Retail 的定位 ATE，也不能替代 B/FL2 四组实验。

### 5.2 既有完整轨迹/参考

- 官方 FL2 Retail：
  - `/home/ywj/slam_data/pcd/retail_street_livo_official/retail_street_livo_poses.txt`
  - `retail_street_livo_poses_v2.txt`
- B 完整回放目录：
  - `/home/ywj/slam_data/output/b_accuracy/retail/retail_full04/`
  - `/home/ywj/slam_data/output/b_accuracy/retail/retail_full_lio01/`
  - 其他 run 可用 `experiments/scripts/paper_matrix/b_traj_report.py` 汇总。
- 历史 FL2 分析工具：
  - `tools/fl2_odo_diff.py`
  - 依赖的部分旧 bag/log 路径当前不存在，不能假设可直接复跑。
- 位姿来源全交叉工具：
  - `tools/pose_source_factorial.py`
  - 它是固定几何/图像的离线着色与位姿来源实验，不是定位 2×2。

使用这些历史数据前必须核对代码版本、时间域、body 定义和参数。历史结论中的“B 视觉 ON/OFF 差异小于跑批噪声”等只能作为先验，不能当作本轮四组结论。

## 6. 请在 D 下统一调整的接口优先级

### P0：唯一轨迹与状态来源

建议每组明确输出并录制以下独立 topic，禁止两个节点共用一个轨迹名：

| 字段 | 建议内容 |
|---|---|
| `lio_pre_visual` | LIO 更新后、视觉前的 `T_wi` 和 `T_wl`，各自独立 topic |
| `visual_post` | 视觉实际接受后的 `T_wi` 和 `T_wl`，各自独立 topic |
| `host_post` | 最终用于传播/建图的宿主状态 |
| `state_time` | 该状态对应的精确时间戳 |
| `image_time` | 图像真实采集时刻 |
| `sequence/frame_id` | 与 `LioFrame`、图像和因子共同关联的 id |

同时记录 `source`、`interface=native/ros/proxy`、`update_level=none/pose6/reproj_iterative/photo19d`、`map_mode`。

### P0：统一时间语义

每个因子至少携带：

```text
image_header_stamp
image_capture_time = header + image_offset
lio_state_stamp
scan_beg / scan_end
observation_host_stamp
factor_create_time
```

需要明确：

1. B 的 `snapshot.stamp=t_pose=raw_image_header+img_time_offset`，不是原始 header；
2. FL2 的 `last_lio_update_time`、`lidar_frame_end_time`、`measures.back().lio_time` 不是同一个概念；
3. 固定世界点观测应更新哪个时刻的状态；
4. 图像时刻位于扫描区间内部时，是否需要 IMU 传播/去畸变后再更新，禁止直接把因子套到扫描尾状态；
5. `max_age` 应比较哪两个时间，未来因子、迟到因子、重复因子分别如何处理；
6. 邮箱是 latest-only 还是按 frame id 配对，拒绝后是否允许重试。

### P0：统一坐标契约

建议在每份 manifest 和每条轨迹中强制写明：

```text
T_il: p_i = R_il p_l + t_il
T_lc: p_c = R_lc p_l + t_lc
T_ic = T_il T_lc
T_wi = T_wl T_il^-1
T_wl = T_wi T_il
```

并明确：

- `/lio/odom` 的 `odom_robo/base_link` 变换；
- FL2 `extT/extR` 与 Super-LIO `lio.extrinsic.lidar_imu` 必须来自同一实际配置；
- `Rcl/Pcl` 是 LiDAR→Camera，不是 Camera→LiDAR；
- 世界左乘 delta 与 body 右乘 delta 分开命名；
- 轨迹评估统一选 `T_wi` 或 `T_wl`，不能在不同组中混用。

### P1：明确“闭环”的数值等级

四组应标注实际等级，不能只写 `inject=true`：

- `observation-only`：只生成因子，不改变宿主；
- `post-update-pose6`：LIO 后单次位姿更新；
- `iterative-reproj-6`：同一视觉迭代中重线性化，但只更新位姿；
- `joint-full-state`：与 LiDAR 同次迭代并更新完整协方差/相关状态；
- `native-photo19d`：FL2 原生光度更新。

若要做严格 2×2，需要决定 FB/SF 是否必须达到 `joint-full-state`。若只比较现有可行的 post-update 方案，也应在报告中明确它们不是等价紧耦合。

### P1：视觉质量与更新量数据

每组每帧至少记录：

- 输入图像数、成功匹配位姿数、处理数、丢弃数及原因；
- 有效特征/地图点数、参与更新的观测行数；
- 初始/最终重投影或光度误差；
- H 信息迹、协方差迹、更新迭代次数；
- `accepted/rejected/stale/duplicate/out-of-order`；
- 每次 `dr/dp`、因子与宿主时间差；
- VIO 的 `total_points` 和实际 EKF 是否收敛；
- LIO 的 Guard 判定及 `total_skipped`；
- LIO/VIO/导出器各自处理耗时、队列深度、播放速率和实际丢帧。

## 7. 继续实验所需的数据/配置

请统一提供或确认以下内容：

1. **目标序列与时间段**：完整 Retail_Street、Bright，还是 banner4；若用 banner4，需要补齐并核对 FL2 配置，不能沿用 Retail 内参/外参。
2. **参考轨迹**：是否有 GT；若无，指定 FL2 官方轨迹为参考，并明确它不是真值。参考需有明确时间域、body 定义和坐标系。
3. **同版本轨迹**：若复用历史 B/FL2 轨迹，需对应代码版本和配置；否则需允许按统一接口重跑。
4. **完整原始输入**：LiDAR、IMU、原始图像及 bag QoS；不能只用已经压缩/转码或降帧后的话题。
5. **标定**：K/D、图像分辨率与 scale、`T_il`、`T_lc`，以及每份配置的 SHA256。
6. **时钟**：图像/LiDAR/IMU 是否同钟；`img_time_offset`、`imu_time_offset`、`lidar_time_offset` 的实测值。Retail 当前配置为 `+0.1 s`，banner4 的跨时钟大偏移不能复用到 Retail。
7. **运行资源**：是否允许完整 bag、较低速率或离线逐帧回放；需要记录是否有其他实验争用 CPU。
8. **精度指标口径**：统一共同时间区间、10 Hz 重采样、时间偏移搜索范围、SE3 对齐方式、ATE/RPE 窗口、跳变阈值，以及参考异常帧处理规则。

## 8. 建议的下一步（不再由本轮直接实施）

1. 先由用户在 D 下确定统一 `LioFrame`、因子时间戳和轨迹 topic 契约。
2. 解决 `/aft_mapped_to_init` 双发布者及图像/状态时刻配对。
3. 在可实时处理或明确降速的同一段数据上取得 F0/S0 基线，确认 Guard 与丢帧不是主要变量。
4. 只先跑通 FB 一帧：验证同一图像、同一 `T_wi/T_wl`、同一世界点下的投影残差与更新方向，再扩展到整段。
5. SF 先验证“零增量/无有效光度更新不回注”，再标定 pose sigma；否则可能把 VIO 的无效或跳变修正直接注入 Super-LIO。
6. 最后运行完整 FF/FB/SF/SB，并用统一评估脚本同时输出轨迹误差、帧间运动、Guard、时延和视觉质量。

## 9. 当前假设状态

| 假设 | 状态 |
|---|---|
| H1：外参/时间/body 口径不一致是主要误差源 | INCONCLUSIVE；已发现多个必须统一的契约风险，但尚未做定量扫描 |
| H2：B 前端观测质量是主要误差源 | INCONCLUSIVE；新 FB/SB 尚未跑真实 bag，不能用旧 Super-LIO 计数代替 |
| H3：split 前后端时间/状态/队列问题引入误差 | 部分确认：Retail 上 VIO 无有效处理、图像等待/丢弃、LIO 积压和 Guard 大量出现；对最终轨迹精度的定量影响未完成 |
| H4：topic 混合、body/时间对齐和回放负载造成“组合误差”假象 | 确认存在评估风险：同一 odom topic 双发布、body 口径不同、Guard/积压明显；尚未计算其虚假误差量级 |
