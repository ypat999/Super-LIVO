# ABC 分区优化交接（2026-12-09）

## 0. 一句话结论

**A/B/C 的核心接线与真实因子路径均有代码和历史运行证据，但不能据此宣称三家原始验收已全部通过。当前前后拆分 FL2 的纯 LIO 轨迹与原版处于同一量级，既有重复实验未显示显著平移差异；完整拆分 LIVO 尚不等价于原版共享 19 维状态的紧耦合 VIO，主要差距是视觉处理连续性、状态回注拓扑和覆盖，而不是轨迹坐标系或尺度出现量级错误。**

本轮没有修改 A/B/C 或 FL2/Super-LIO 主算法；只补充了 D 实验脚本的 `d_fl2_vio`、`d_fl2_vio_pose6` 模式，并修正轨迹评估结果的参考来源标签。未 commit、stage、push、revert，也未回滚其他 Agent 的修改。

## 1. 精度口径：官方 FL2 暂作基准，但不是独立真值

按用户本轮决定，可将官方 FL2 作为比较基准。正式表述统一为：

> 以官方 FL2 `poses_v2` 为相对参考的轨迹一致性、重复性和同刻直接差。

不得写成“独立绝对 ATE 已证明”或“真实精度提升”。原因：

- `/home/ywj/slam_data/pcd/retail_street_livo_official/retail_street_livo_poses_v2.txt` 是官方 FL2 的 IMU 状态输出，来自 `img_en=1` 的完整 LIVO 重复轮，不是外部定位/动捕真值。
- Retail bag 只有 IMU、LiDAR、左相机图像，无独立真值话题。
- 官方轨迹生成代码在 `third_party/FAST-LIVO2-ROS2/src/LIVMapper.cpp` 中写出 `last_lio_update_time + _state`，仍属算法状态。
- 若以后获得独立真值，必须显式使用 `--independent-ground-truth --ground-truth-source <来源>`，并重算，不能沿用本报告标签。

统一评估窗口：

```text
t_min = 946685439.099652
t_max = 946685572.699341
SE3、无尺度、max_dt = 0.03 s
```

原点约定：

| 轨迹 | 原点 | 评估参数 |
|---|---|---|
| D `pre/post/vio` | IMU | `--origin imu` |
| 原版 `/aft_mapped_to_init`，录制为 `pre.tum` | IMU | `--origin imu` |
| 原版 `/aft_mapped_lidar_to_init`，录制为 `post.tum` | LiDAR | `--origin lidar` |
| 原版 `/vio/odom_lidar`，录制为 `vio.tum` | LiDAR | `--origin lidar` |
| 官方 `poses_v2` | IMU | `--reference-origin imu` |

`T_IL=[0.04165,0.02326,-0.0284] m`，Retail `R_il=I`。评估脚本先做 `T_wl=T_wi T_il` 的原点统一，再做 SE3 对齐。旧评估中重复减杆臂得到的 4–6 cm 结果已作废，不得继续引用。

## 2. Retail Street 新跑结果

原始证据目录：

```text
/home/ywj/slam_data/output/d_unified_abc_20261208/handoff_abc_20261209/
```

本轮运行时的临时根目录为 `/home/ywj/slam_data/output/d_abc_handoff_20261209`，完成后已整体迁移到上述统一目录。历史 `manifest.json`、评估 `provenance.command` 和日志中若仍出现旧绝对路径，属于当时的原始记录，不应改写；查找对应 run 时将旧根前缀替换为新证据目录即可。新生成的 `comparison.json` 已使用迁移后的路径。

### 2.1 同轮纯 LIO：无量级/发散差异，但不是逐位相同

| 配置/run | 状态 | TUM 行数 | 最大间隔 | 官方相对平移 RMSE | 官方相对姿态 RMSE |
|---|---|---:|---:|---:|---:|
| D `d_lio_only_008`，post=pre | VALID / CLEAN_EXIT | 725 | 1.500 s | 4.263 cm | 0.230° |
| 原版 `native_lio_004`，pre | VALID / CLEAN_EXIT | 901 | 1.100 s | 3.702 cm | 0.471° |

- D 与原版都覆盖到相同的末尾 stamp `946685572.899796`，末端均回到起点附近；未见 NaN、坐标尺度错误或轨迹发散。
- D 本次帧数偏少，且有最大约 1.45 m 的单步跳变；原版也存在约 1.10 s 间隔。回放非确定性和处理停顿必须继续记录。
- 同刻直接比较 `d_lio008_vs_native_lio004.json`：SE3 对齐 ATE **1.593 cm / 0.401°**，但只配对 **631/892** 个原版候选时刻，允许部分覆盖，不能称为全时刻逐位等价。
- 两组的 10 s RPE 都因有效采样不足而为 `insufficient`；不得把缺失样本写成 0。

### 2.2 既有 LIO 重复性：差异小于运行间波动

同一官方窗口、IMU 原点、SE3：

| 配置 | n | 平移 ATE RMSE，均值±样本标准差 | 姿态 RMSE，均值±样本标准差 |
|---|---:|---:|---:|
| D LIO-only | 5 | **3.82±0.93 cm** | **0.314±0.106°** |
| 原版 LIO-only | 3 | **3.43±0.38 cm** | **0.396±0.131°** |

- 均值差约 0.39 cm，小于 D 自身标准差；样本量小且非配对，不做显著性宣称。
- 结论：**平移一致性未见值得优先处理的系统性精度差距；姿态和运行连续性仍需观察。**
- 这 5+3 组是 LIO-only，不得与下面的 VIO 模式混为一组。
- 5 组 D 重复中的 `d_lio_full_001` 使用 ELF `d51a7a61…`，其余 4 组及本轮 `d_lio_only_008` 使用 `53153957…`。因此 n=5 是“既有 D LIO 重复样本”的统计，不是单一当前 ELF 的严格 n=5；若需要二进制级重复性结论，应剔除 001 或重跑。

### 2.3 完整/并行 VIO：不能宣称与原版等价

| 配置/run | 状态 | pre/post/vio 行数 | VIO 最大间隔 | pre 官方相对 ATE | vio 官方相对 ATE |
|---|---|---:|---:|---:|---:|
| D `d_fl2_vio_001`，并行 VIO、不回注 | VALID / CLEAN_EXIT | 1011 / 1011 / **764** | **1.600 s** | 3.178 cm / 0.305° | 2.788 cm / 0.470° |
| 原版 `native_vio_005` | VALID / CLEAN_EXIT | 1023 / 1023 / **1022** | 0.201 s | 1.246 cm / 0.383° | 1.332 cm / 0.515° |
| 原版 `native_vio_004`，重复背景 | VALID / CLEAN_EXIT | 1023 / 1023 / 1022 | 0.201 s | 1.165 cm / 0.294° | 1.234 cm / 0.399° |

关键事实：

1. `d_fl2_vio_001` 的 `pre.tum` 与 `post.tum` 原始文件 SHA-256 完全相同：

   ```text
   6325644b4164f5ad4bb328d287ba64dfd7ccffa3a6a2dac88c25b263c4c0ee4a
   ```

   这证明该次配置没有外部因子修改 post，不证明所有 A/B/C 注入模式都相同。

2. D 的 `fl2_vio_node` 虽调用原版 `VIOManager::processFrame`，但只发布 `fl2-vio-pose`；LIO 不消费时，LIO 的 IMU 传播、速度、bias、重力、协方差不会被 VIO 更新。

3. 原版 VIO 与 LIO 共享 19 维状态，VIO 会影响后续 LIO。因此原版 VIO 模式下约 1.2 cm 的 LIO 结果**不能**当作 native LIO-only 基线，也不能把它与 D 并行 VIO 的差值全部归因于“拆分通信开销”。

4. D VIO 与原版 VIO 的直接配对 ATE 为 **2.381 cm / 0.151°**，仅 **763/1012** 个原版候选时刻可配对；这是实际重叠时刻上的轨迹差，缺失的约 24.6% 候选覆盖必须同时报告。

### 2.4 pose-6 回注探针：消息可应用，但修正量微弱

`d_fl2_vio_pose6_60s_001`：

- 限定 `--only-source fl2-vio-pose`；397 条 trace 中 **269 applied**。
- applied 修正量：旋转最大 **2.612e-6 rad**、中位数 **5.547e-7 rad**；平移最大 **3.124e-5 m**、中位数 **4.600e-6 m**。
- 60 s 窗口播放退出码 124，状态 `DEGRADED`，不进入全窗口精度表。
- 结论：**消费链路存在，但该探针没有证明有效精度改善。** 不得用 applied 计数替代轨迹收益，也不得把该模式称为原版 19 维 VIO 等价实现。

### 2.5 结果文件

- `comparison.json` / `comparison.csv`：本轮各流统一窗口指标、覆盖率、行数、最大间隔。
- `official_common_window/*.json`：每次评估完整 provenance、SE3 变换、ATE/RPE 和排除原因。
- `d_lio008_vs_native_lio004.json`：纯 LIO 直接配对。
- `direct_d_post_vs_native_pre.json`：D 并行 VIO 的 LIO 与原版 VIO 模式 LIO 直接配对，1000 samples。
- `direct_d_vio_vs_native_vio.json`：VIO 直接配对，763 samples。
- `elf_sha256.txt`：关键 ELF 哈希。
- `test_logs/`：本轮测试输出，包括一次因未 source ROS 导致动态库缺失的失败日志和随后的正确环境通过日志；后者才是有效测试结果。

## 3. ABC 需求逐项核对与交接边界

状态含义：**代码存在**不等于**原始 AC 全部通过**；**历史真实 applied**不等于**当前源码重新验收**；**D 通用适配修复**不等于**旧独立节点恢复**。

### A：可继续优化前端与有效观测，先补齐完整验收证据

已实现：

- m 维重投影因子：`solution_a_lightweight/super_livo_visual_a/src/combo/a_lio_image_node.cpp:407-452`，构造 `KIND_REPROJECTION_M`。
- 6D correction 路径：同文件约 `471-519`。
- FL2 修正帧桥：`solution_a_lightweight/super_livo_visual_a/src/combo/fl2_pose_bridge.cpp:203-265`，含时间/帧/有限性/信息矩阵/限幅检查、世界左乘及位姿字段重算。
- 分组入口：`solution_a_lightweight/super_livo_visual_a/scripts/run_combo_group.sh`。
- D 统一 A exporter：`solution_d_fastlivo2/ws_src/visual_factor_adapters/src/a_pipeline_factor_exporter.cpp`。

历史证据：

- `.trae/specs/a-fl2-image-combos/results.md` 记录 Super applied=136、no-inject=0；FL2 桥 applied=10/13，VIO processed=6，相关单测通过。
- `processed` 不是视觉状态更新数，不能据此宣称完整 LIVO 等价。

未闭环：

- AC-1 的普通 A 构建隔离、AC-2 四组完整匹配、AC-5 的“修正帧被 FL2 VIO 消费”及完整 AC 仍需按当前源码复核。
- 本轮未重新构建/运行 A 自身完整矩阵；上述为代码与历史运行证据。
- 不要把 A 的 m 维 Super 因子与 6D FL2 correction 混称，也不要把 D 的 A exporter 与 A 独立桥当成同一路径。

A 下一步优先级：

1. 在当前工作树重新构建 A 原 app 与 combo 可选组件，保存依赖清单和哈希。
2. 串行复跑 `superlio/fl2 × image=none/a × inject=false/true` 所需矩阵，至少记录有效 KLT、深度、观测、published、applied/rejected。
3. 再优化跟踪、深度、时间偏移和有效观测数；不要先放宽门限制造 applied。

### B：单 ESKF 同迭代路径真实存在，先补数学与接受率验收

已实现：

- 当前位姿、H/r 与视觉迭代入口：`solution_b_tight_coupled/super_livo_visual_b/src/app/visual_b_app.cpp:206-323`。
- 注册到宿主迭代：同文件约 `766-775`。
- 累加进 Super-LIO 同次更新：`third_party/Super-LIO/src/super_lio/src/lio/super_lio.cpp:3636-3654`，并在约 `3298` 的迭代流程中调用。
- 旧的二次视觉入口为空，避免重复更新。
- `debug.enable` 开关位于 `solution_b_tight_coupled/super_livo_visual_b/config/visual_b_params.yaml`。
- D 另有 `b_factor_exporter.cpp → FL2 post-update pose-6`，这是**另一条延迟位姿观测路径**，不能算作 B 原 Super-LIO 进程内单 ESKF 同迭代需求。

本轮验证：

- 直接运行已有 `/home/ywj/git/Super-LIVO/build/super_livo_visual_b/test_visual_factor`，输出 `visual factor tests passed`，最大 Jacobian 误差约 `1e-7`。
- 该测试二进制早于部分当前源码，且测试源码只覆盖投影 FD、延迟映射、扰动变换等；不能替代当前 Release 重建和 AC-2 全项。

未闭环：

- `spec.md` AC-2 明确要求的非零杆臂、非单位姿态、非对称 6×6 信息矩阵、白化 H/b 往返误差 ≤1e-10、禁止非法 Cholesky，未见完整自动化测试证据。
- AC-3 的两包完整回放、非过期视觉因子接受率 ≥90%、过期/外点/信息量统计未由本轮证据闭合。
- 本轮没有重新跑 Retail 与 Bright_Screen_Wall 的 B ON/OFF 双包矩阵。

B 下一步优先级：

1. 先重建当前 Release 与测试，补白化往返、非对称信息矩阵拒绝、非单位外参测试。
2. 用同一输入记录有效帧、过期帧、外点率、接受率和视觉信息量；长期 `used=0` 时不得宣称紧耦合生效。
3. 再优化权重、锚点、视差和迭代一致性。D 的 `factor_info_scale=s` 同时乘 H/b，信息权重等效为 `s²`，不要与 B 自己的协方差/信息上限混为一个参数。

### C：先认领维护边界，再重建当前源码并关闭旧问题

存在两条不能混写的实现线：

1. **C 独立旧适配包**：`solution_c_high_precision_vio/super_livo_visual_c_split_bridge/`
   - exporter：`src/c_factor_exporter.cpp:323-355`。
   - FL2 pose-6 updater：`include/.../fl2_pose6_updater.hpp:132-194`。
   - 专属节点：`src/fl2_c_lio_node.cpp`。
   - 四组矩阵：`scripts/run_matrix.sh`。
   - 历史结果：Super-C 曾 published=0/applied=0；旧 FL2-C 有首帧崩溃记录。只有合成探针 applied，不能当作真实视觉闭环。

2. **D 统一 C adapter/host**：`solution_d_fastlivo2/ws_src/visual_factor_adapters/src/c_factor_exporter.cpp`
   - 后续 retry、代际、payload 释放、锁序、图像边界等修复落在这里。
   - 后续真实运行有 C published 与 FL2 applied/rejected 记录，但不能据此宣称旧 C 独立节点已恢复。

本轮 D 层验证：

- `test_visual_adapters` 与 `test_snapshot_retry` 合计 **2/2 通过**；这不是“retry 和图像边界各一项”。
- `test_depth_service` 属于 fast_livo_split 4/4 中的一项；全部 split 测试本轮通过。
- retry 使用 `entry.generation`，claim 精确匹配 `(key,generation,attempts)`，payload 按 `(key,generation)` 释放；reset/publish 锁序为 `publish_mutex_ -> history_mutex_`。
- 图像边界按 scaled 实际宽高：640×512 接受 `u=639/v=511`，拒绝 `u=640/v=512` 和负值。
- 未做 TSan，也未做真实慢 publish/trace + reset 并发压力，不能宣称并发问题已被形式化证明不存在。

C 自身测试注意：

- 本轮在已构建的旧 `solution_c_high_precision_vio/build/super_livo_visual_c` 上运行，8 项中 7 项通过，`test_init_aligner` 失败：输出 scale≈0.999608，而合成真值为 2。
- 但该测试二进制时间为 **2026-12-04 02:57**，早于 `vio_aligner.cpp` 的 **2026-12-04 09:57** 修改。因此只能记为“旧二进制失败，当前源码待重建复核”，不能宣称当前源码仍有同一缺陷。
- 日志：`test_logs/c_legacy_binary_ctest_sourced.log`。

C 下一步优先级：

1. 明确后续维护的是旧独立包还是 D 统一 adapter，避免两份 C exporter 重复修复。
2. 重建当前 C 源码，先复核 `test_init_aligner`，再处理 `.trae/specs/fl2-c-vio-improvements-20261208/tasks.md` 中仍 pending 的 I-1～I-5；D Task 8/9 完成不等于这些旧 issue 全部关闭。
3. 重算比较报告并修正仍读取旧 TUM 文件名的分析脚本。
4. 先解决真实有效快照、深度/尺度、跟踪与图像空洞，再讨论放宽因子门限。

## 4. 本轮构建、测试与版本

主仓基线：

```text
8885f320996fc0baa7630daf84807359dc337be5
```

原版 FL2：

```text
248c35c4ecae7dd6f97f07080232daf007f2fa9c
```

独立工作区：

```text
/home/ywj/slam_data/output/d_unified_abc_20261208/rebuild_ws
/home/ywj/slam_data/output/d_unified_abc_20261208/native_ws
```

关键 ELF：

```text
fl2_lio_node       53153957506ff63f9d1414b1344c43a73de343c2b878193f528b4c7463e33e93
fl2_vio_node       1aeb91a74b91673779f1df60a8c2cf4133667ecb8fd88589e735a6f857cf05d2
a_exporter         6273cffeb7da6ce715c3c69da56916016b9fbb4b89c600d199dfd981965287cd
b_exporter         33ad6cd2618947d53d94661db967172ef5079a32a5fe4babf79a3da629bbcf89
c_exporter         497449d383327e64f5a5f3fb998b24b4618cf326f25cddb6f76a599536be3587
native mapping     355cbf4ef807cc0b1192c1a8cee84e09a9c1f512e53ca105de300d97fbc805c5
```

本轮在 source ROS 和 rebuild workspace 后复跑：

```text
fast_livo_split          4/4 passed
visual_factor_adapters   2/2 passed
super_livo_split_bridge  2/2 passed
trajectory_accuracy.py --self-test PASS
```

注意：

- 运行测试前必须 `source /opt/ros/humble/setup.bash` 和对应 `install/setup.bash`；裸 shell 的 `libros2...so` 缺失不是代码失败。
- 本轮没有重新编译上述 ELF；它们与此前 D 整改验证使用同一哈希。A/B/C 当前源码若晚于对应二进制，接手后必须先重建再下当前源码结论。

## 5. 复现命令

### 5.1 环境

```bash
source /opt/ros/humble/setup.bash
source /home/ywj/slam_data/output/d_unified_abc_20261208/rebuild_ws/install/setup.bash
```

原版运行另 source：

```bash
source /home/ywj/slam_data/output/d_unified_abc_20261208/native_ws/install/setup.bash
```

### 5.2 新完整拆分并行 VIO

```bash
python3 /home/ywj/git/Super-LIVO/solution_d_fastlivo2/scripts/fl2_experiment.py \
  --mode d_fl2_vio \
  --out /home/ywj/slam_data/output/d_unified_abc_20261208/handoff_abc_20261209/repeat_d_fl2_vio_002 \
  --rate 0.25 --cpus 4-7 --timeout 1800
```

### 5.3 纯 LIO / 原版

```bash
python3 /home/ywj/git/Super-LIVO/solution_d_fastlivo2/scripts/fl2_experiment.py \
  --mode d_lio_only --out <独立目录> --rate 0.25 --cpus 4-7 --timeout 1800

python3 /home/ywj/git/Super-LIVO/solution_d_fastlivo2/scripts/fl2_experiment.py \
  --mode native_lio --out <独立目录> --rate 0.25 --cpus 4-7 --timeout 1800
```

### 5.4 pose-6 回注探针

```bash
python3 /home/ywj/git/Super-LIVO/solution_d_fastlivo2/scripts/fl2_experiment.py \
  --mode d_fl2_vio_pose6 --only-source fl2-vio-pose \
  --window 60 --out <独立目录> --rate 0.25 --cpus 4-7 --timeout 900
```

### 5.5 重算本轮官方相对表

```bash
python3 /home/ywj/slam_data/output/d_unified_abc_20261208/handoff_abc_20261209/evaluate_handoff.py
```

每次使用新的输出目录；不要覆盖或删除失败/降级 run。Runner 自动选择并核验 ROS domain，不要固定假设 201–216 空闲。

## 6. 后续共同实验纪律

1. **单变量**：一次只改 A/B/C 自己的前端、权重或门控；不要同时改 D runner、外参、时间偏移和主算法。
2. **同输入**：保存 bag、rate、start/window、QoS、CPU 亲和、ROS env、参数/标定哈希、源码 diff 和 ELF SHA。
3. **先看有效性**：`status/exit_class`、末尾覆盖、最大 gap、行数、首帧延迟、播放退出码、段错误事件必须与 ATE 一起报告。
4. **再看因子**：published、valid observations、applied/rejected/stale/duplicate、dr/dp、残差下降和 trace 缺一不可。
5. **不混路径**：Super-LIO 单 ESKF 同迭代、FL2 m 维重投影、FL2/A/C pose-6 后更新、原版 19 维共享状态是四种不同语义。
6. **不伪造精度**：官方 FL2 只是相对参考；无独立真值不得声称绝对 ATE 改善。样本不足的 RPE 保留 `insufficient`，不能置零。
7. **进程安全**：只停止本任务记录的 PID/PGID，禁止全局 `pkill`、清理 `/dev/shm` 或删除他人输出。
8. **Git 边界**：当前工作树混有多方修改。按文件和 hunk 认领；不得整体 checkout/revert，不得擅自 stage/commit。

## 7. 尚未闭环的 D 公共事项（不属于 ABC 算法本身）

- 约 40 s 停更/SIGSEGV 根因未通过当前 ELF 的线程栈或 gdb backtrace 闭环；本轮只能说相关完整 run 未复现，不能说根因已修复。
- raw image header、独立 exposure、applied-wall 覆盖率、relay 心跳、scan sequence 全量 join 和话题端点级发布者归属仍不完整。
- B 同输入修复前后 decisions/weights 对照、A/C 全量精度重复、C TSan/真实并发压力未完成。
- 因此本交接是“**ABC 可按边界继续优化 + 纯 LIO 基线可参考**”，不是 D 统一整改所有 AC/TR 的最终验收报告。完整历史限制见同目录 `review.md` 与 `tasks.md`。
