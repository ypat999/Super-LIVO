# D 方案整改任务书：使 FL2 LIO+B 达到可做精度与原生 VIO 对比的状态

日期：2026-12-08  
适用目录：`solution_d_fastlivo2`  
执行方：负责 D 方案的 agent  
验收方：后续精度/对比实验负责人

## 0. 一句话目标

先把 **回放隔离、输入同步、完整轨迹、运行可重复性、版本可追溯和退出崩溃** 修到可实验状态，再用**带真值或独立精度指标的同口径实验**判断权重与架构差距。

**不要再仅凭以下现象宣称“精度提高”：**

- 单帧/逐帧重投影残差下降；
- 位姿修正量增大；
- 协方差下降；
- 路径长度、终点或未对齐 ATE 的跨 run 差异；
- 与 proxy VIO 的对比。

当前没有真值 ATE 证据。此前的微米至毫米级修正小于同条件 LIO-only 的 run-to-run 终点波动，不能据此排名。

---

## 1. 不得越过的边界

1. 只修改 `solution_d_fastlivo2` 的适配、启动、录制、实验脚本和本文档。
2. **不得修改** A/B/C 方案、`third_party/FAST-LIVO2-ROS2`、Super-LIO 主算法来绕过问题。若确认必须修改主算法，先停下来提交证据和最小复现，由负责人另行授权。
3. 不 commit、不 staged、不回滚其他并行任务的修改。
4. 不执行全局 `pkill`，不清理 `/dev/shm`，不删除其他任务的输出。
5. 只能停止**已核实属于本任务**的 PID/进程组；停止前记录 PID、命令行、环境变量中的 `ROS_DOMAIN_ID` 和输出目录。
6. 不复用其他任务的 ROS domain。每次启动前枚举相关进程的 domain；优先在 `201–216` 内选择已核实空闲值。`225/226/228` 近期有其他任务；`234–243` 在本机出现过 CycloneDDS 端口越界，不要使用。
7. 不在活动回放期间重编或覆盖正在使用的 install。需要新二进制时使用新的输出目录和哈希标识。
8. 复杂 WSL/PowerShell 逻辑写入 `/tmp/*.sh` 后执行；不要把含 `$`、引号、管道或重定向的长命令直接交给 PowerShell。
9. 不覆盖历史结果。新实验写入新目录；失败 run 保留并标记原因。
10. 不主动新建额外报告文档；本任务书要求的整改记录和机器可读实验摘要除外。

---

## 2. 已知基线与证据入口

总索引：

`/home/ywj/slam_data/output/fl2_lio_b_improvements_20261208/EXPERIMENT_INDEX.json`

关键结果：

- 矩阵与权重诊断节点 install SHA256：  
  `49ad5153482d671e67a3fdec4747f2ea7874c0105567ee8ceebf03eef9c1fe43`
- 清理后最终节点 install SHA256：  
  `ffab9169880fa7ae16190acae9ad2850fa9e7244f30a73123c31eaac3a727a4a`
- 最终源码：  
  `36eabd7db9cccf1c029f9ab4f9d152aeb59190f92431fb1ea3d9cd693aca1554`
- 最终 CMake：  
  `b76c870c4439f63d4a9fe7956b19e8363eaeb550633c1384cfd300cd55a72497`
- 原生 FL2 可执行文件：  
  `/tmp/fl2_consistent_20261208/install/fast_livo/lib/fast_livo/fastlivo_mapping`  
  SHA256 `7f360c765f911bbfcb5ea4e67b24fbd08cf64ae04d62011f8fe556e5ef3e7444`
- 原生比较摘要：  
  `/home/ywj/slam_data/output/fl2_native_comparison_20261208/native_comparison_summary.json`
- Eigen ABI 证据：  
  `/home/ywj/slam_data/output/fl2_lio_b_improvements_20261208/crash_evidence/eigen_allocator_abi_evidence.txt`

已完成的参数诊断，不需要无新证据地重复扫描：

- FIFO4：stale 增多、applied 减少，无明确收益；FIFO=1 更合适。
- 同帧相对残差 MAD 异常点过滤阈值 10 px：少量剔除，无明确残差收益。
- 迭代上限 5：实际 2–3 轮即收敛，残差几乎不变。
- 先验协方差×10/×100、`factor_info_scale=10`：修正量随权重增大；只有同 run 残差证据，没有精度证据。
- `factor_info_scale=s` 同时乘 H 和 b，信息矩阵实际乘 `s²`。
- prior inflation 只放大求解用先验，提交后恢复原协方差；因此 prior×10/100 组 P1 相对 P0 的下降为 0 是预期现象。
- 默认只提交 6D 位姿，不更新速度、零偏、重力。

---

## 3. P0：必须先完成的整改

### P0-1. 建立一个可靠、可重复的单次回放入口

在 `solution_d_fastlivo2/scripts/` 内提供或完善一个统一入口（建议 `run_fl2_replay.py` 或 `.sh`，不要继续扩散一次性 `/tmp` 脚本），至少支持：

- `--config`：`d_lio_only` / `d_b` / `native_lio` / `native_vio`；
- `--bag`、`--start`、`--window`、`--rate`；
- `--cpus`，默认不要与其他任务冲突；
- `--domain auto`：自动枚举并确认空闲 domain，或接受显式 domain 并检查；
- `--out`：必须是不存在的新目录；
- `--native-fl2-prefix`、`--d-workspace`、`--msg-workspace`、`--adapter-workspace`；
- `--record-topic` 可重复；
- `--expected-node-sha256`，启动前校验实际 install 文件；
- `--timeout`、`--grace`；
- 统一 ROS env、CycloneDDS、QoS、图像时间 relay 和参数文件。

**必须修复 domain 自动分配逻辑：**不能简单使用“固定起点 + run 序号”。此前 `s7` 因此落入其他任务的 domain 225，`recv/applied/future` 明显异常。

启动后、正式采集前进行隔离检查：

1. 本节点的 ROS domain 与 manifest 一致；
2. 本 run 只出现预期的 relay、B exporter、recorder 和 mapping 节点；
3. 不允许收到无法解释的外部 factor、frame、odom 或 image-time 数据；
4. 对 B run 记录 factor 的 `source`、`frame/sequence` 和发布进程标识（若消息尚无发布者标识，可用 domain 隔离 + 进程拓扑审计替代）；
5. 一旦发现外部话题/因子，立即中止并标记 `CONTAMINATED`，不要继续跑完整窗口。

验收：连续两次启动同一配置，manifest 中 domain、节点拓扑、参数、QoS、二进制和消息库哈希完整；不存在外部节点或外部因子。

---

### P0-2. 修复并统一 FL2 LIO-only 的图像时间同步条件

已确认当前 FL2 分支在 `split.vio_update_en=false` 时：

- 不订阅原始图像；
- 订阅 `/lio/fl2/image_time`；
- 没有图像时刻会在 `sync_packages()` 中一直等待；
- 仅启动 rosbag 和 LIO 节点不会产生轨迹。

要求：

1. D 的 LIO-only 入口**始终显式启动并校验** `fl2_image_time_relay`，除非使用等价且经过验证的图像时钟源。
2. 校验 relay 实际发布的 image-time 话题、QoS、时间偏移和帧率。
3. 校验 LIO 确实进入 `processImu` / `stateEstimationAndMapping`，不能仅以“收到 Lidar/IMU 回调”或“bag play_rc=124”判定成功。
4. 对“只有传感器回调、长时间没有状态帧/odom”的情况增加 watchdog，并将 run 标记为 `STALLED`。
5. 不要通过打开原生 VIO 来伪装 LIO-only；`split.vio_update_en`、`enable_fl2_vio`、B 注入开关必须分别记录。

验收：原生和 D 的 LIO-only 均能从 bag 起始阶段持续产生状态帧，直到本实验窗口结束。

---

### P0-3. 查明并消除约 40 s 后停止 odom / 轨迹提前终止

失败证据：

`/home/ywj/slam_data/output/fl2_native_comparison_20261208/native_lio_relay_rep1_20261208_v3/`

现象：

- 有 image-time relay，domain 201 正常；
- 初期出现 `FIRST LIDAR FRAME` 和 Guard；
- TUM 只有 188 行、覆盖约 39.8 s；
- 最后位姿时间约 `946685497.799527`，而完整窗口应到 `946685539.7` 附近；
- 进程未在播放中退出，但之后不再产生有效 odom，SIGINT 后出现 `-11`。

要求采集：

1. 节点 stdout/stderr、Guard 计数、最后 Lidar/IMU/image-time 时间戳；
2. `sync_packages` 队列长度和丢弃原因；
3. `processImu`、Guard pass/skip、`stateEstimationAndMapping`、odom 发布各自的计数与最后时间；
4. 主线程是否阻塞、死锁、异常或极端状态；
5. CPU 亲和性、实际播放速率、处理滞后和队列积压；
6. 如崩溃，保留 core/backtrace，但不得再用 ASAN 全量慢放结果替代 Release 路径结论。

优先在 D 适配层、启动参数、relay、队列和录制链路中定位。若证据指向 FL2 主算法，提交最小复现、线程栈和代码行号，不直接改主算法。

验收：连续 3 次完整 LIO-only 回放均无中途停更；每次轨迹覆盖达到 P0-4 的完整性标准。若仍有偶发停更，必须给出可复现条件、发生概率和明确分类，不能将失败 run 从统计中静默删除。

---

### P0-4. 定义机器可判定的“完整有效 run”

建议至少保存以下字段：

```json
{
  "play_rc": 124,
  "early_crash": false,
  "stalled": false,
  "contaminated": false,
  "trajectory_rows": 0,
  "trajectory_first_s": 0.0,
  "trajectory_last_s": 0.0,
  "trajectory_duration_s": 0.0,
  "expected_bag_end_s": 946685539.7,
  "end_missing_s": 0.0,
  "max_odom_gap_s": 0.0,
  "guard_skipped": 0,
  "guard_forced_pass": 0,
  "lio_state_frames": 0,
  "visual_factors_received": 0,
  "visual_factors_applied": 0,
  "post_sigint_death": false
}
```

最低完整性门槛（针对当前 Retail Street 165 s 播放窗口）：

1. `play_rc=124`，且 launch/节点没有播放中异常退出；
2. odom 最后时间不早于窗口末尾 **2 s**；若处理滞后导致 bag 已播完但节点仍在追赶，应保留节点运行直到队列排空或达到明确的 drain timeout，不能仅凭 `play_rc=124` 结束；
3. 轨迹覆盖不少于 **78 s**，且首帧后没有超过 **3 s** 的 odom 空洞；若出现，必须标 `DEGRADED`，不得进入主精度表；
4. 记录 `dt`、最大 gap、路径长度、最大单步跳变、Guard skipped/forced-pass；
5. B run 还必须有非零 applied，且 factor 时间戳、source、sequence 连续可审计；
6. 所有失败、提前停止、domain 冲突、缺图像时钟、DDS 错误均有独立状态，不得只写“无效”。

注意：**轨迹行数多不等于完整**；必须检查首尾 bag 时间和最后 odom 时间。

---

### P0-5. 保证轨迹实时落盘且话题口径一致

现有 `record_trajectory.py` 在打开文件时使用行缓冲，但退出依赖 `rclpy`/KeyboardInterrupt；`/tmp/record_fl2_lidar_tum.py` 曾在退出时才集中写文件，不利于判断是否中途停更。

要求：

1. 录制器逐条 flush，并定期输出 `count / last_stamp` 心跳；
2. 捕获 SIGINT/SIGTERM，正常 close；异常退出时也保留已写数据；
3. 记录 QoS、话题类型、frame_id、child_frame_id 和话题 remap；
4. D 的 `pre_visual`、`post_visual` 与原生 `/aft_mapped_lidar_to_init` 必须统一为**同一 LiDAR 映射坐标系和同一时间定义**；
5. 不得将相机系 VIO odom 与 LiDAR 系 odom 直接比较；
6. 每个 run 同时保存原始话题元数据和排序去重后的 TUM；
7. recorder 自身失败必须使 run 标为 `RECORDING_FAILED`，不能用空 TUM 继续分析。

验收：在回放过程中即可通过文件末尾时间判断是否停更；每个有效 run 的 pre/post 行数、时间戳与 LIO 状态帧可对应。

---

### P0-6. 固化版本和参数来源，禁止 manifest 张冠李戴

此前出现过：启动时源码已清理，但实际运行的是旧冻结二进制，manifest 的 `lio_sha256` 却记录当前源码哈希。

要求 manifest 必须记录：

- 实际运行 install ELF 的 SHA256；
- 对应 build 目录未 strip ELF 的 SHA256（如可得）；
- 启动前从 `/proc/<pid>/exe` 或实际命令路径再次确认的 SHA256；
- 源码 HEAD/commit、工作区 diff 哈希或关键源文件哈希；
- 消息库、B exporter、B 配置、FL2 静态库/可执行文件、QoS、launch 文件哈希；
- 所有影响行为的参数完整快照，包括默认值，而不只是非默认环境变量；
- `ROS_DOMAIN_ID`、RMW、CPU affinity、开始/结束时间、bag offset/rate/window。

验收：任意历史 run 都能仅凭 manifest 找到“实际执行的二进制 + 参数 + 源码版本”。若源码哈希与二进制不匹配，必须显式标为 `SOURCE_BINARY_MISMATCH`，不得推测二者等价。

---

### P0-7. 修复或隔离退出阶段 SIGSEGV

多个完整 D run 和部分原生 FL2 run 在 SIGINT 后出现 `exit code -11`。它不应被误判为回放中崩溃，但也不能一直忽略。

要求：

1. 对最终 D 节点抓取一次可复现的 SIGINT 后 backtrace，定位到具体析构/线程关闭顺序；
2. 先在适配层修复可控的 publisher、callback、线程和 hook 生命周期：先停止输入与 worker，再销毁 mapper、点云、订阅和 executor；
3. 若问题位于 FL2 原生析构，给出证据并明确标记为上游问题，不修改主算法；
4. 退出码分类至少包括：`CLEAN_EXIT`、`POST_SIGINT_SEGV`、`EARLY_CRASH`、`PLAYBACK_ERROR`；
5. 不允许通过 `kill -9` 或忽略 SIGINT 制造“干净退出”。

验收（理想）：连续 3 次完整 D-B 回放均 `CLEAN_EXIT`。  
若无法达到：必须提供最小 backtrace 和上游归属，并保证 `POST_SIGINT_SEGV` 不影响已落盘轨迹的有效性分类。

---

## 4. P1：达到可重复精度实验状态

### P1-1. 先量化同配置 run-to-run 离散度，而不是继续扫权重

在隔离、无其他高负载实验干扰的条件下：

1. D LIO-only：至少 **5 次**完整有效 run；
2. D+B 默认配置：至少 **5 次**完整有效 run；
3. 原生 FL2 LIO-only：至少 **3 次**完整有效 run；
4. 原生 FL2 VIO：至少 **3 次**完整有效 run；
5. 如有充分时间，D+B 每个待比较权重组至少 **3 次**，不要只靠单次 run。

每轮记录：

- 轨迹覆盖、末尾缺失、最大 gap、Guard、CPU/播放滞后；
- 路径长度、终点分布；
- 若有真值：ATE RMSE、平移/旋转 ATE、RPE，统一 Sim(3)/SE(3) 对齐规则；
- 若无真值：只报告重复性和失败率，不输出“精度提升”排名。

建议预先规定主指标：

- 有真值：固定时间区间、固定对齐方式的 ATE RMSE 为主，RPE/最大误差为辅；
- 无真值：完整 run 比例、轨迹覆盖、终点/路径离散度和独立闭环误差仅作诊断，不替代 ATE。

验收：给出各组均值、标准差/中位数、极差和失败/剔除数量。只有当待测改进的效应量显著大于同配置离散度时，才进入进一步调参。

---

### P1-2. 解决“处理速度不同导致不是同一段轨迹”的混杂

当前 0.5× 播放并不能保证每次处理相同数量的帧：Guard、掉帧和延迟会改变轨迹覆盖。

要求选择并固定一种可比较方案：

- **方案 A（推荐）**：离线逐袋/分块处理，允许节点充分追赶，按 bag 时间处理完整区间，不因实时跟不上而丢帧；
- **方案 B**：进一步降低播放速率并验证队列不积压、Guard 不再因 CPU 滞后跳过；
- **方案 C**：若必须实时回放，固定帧率/跳帧策略，并只比较共同有效时间区间，同时报告被跳过的 Lidar 帧。

无论哪种方案，都必须记录：

- 输入 Lidar 帧数、进入 `processImu` 帧数、Guard pass/skip 数、实际状态更新帧数；
- 图像输入、B 导出、factor 接收/过期/重复/应用数量；
- 端到端延迟和队列深度。

验收：同一对比组的有效状态帧覆盖和 bag 时间区间基本一致；若不一致，不能直接比较 ATE。

---

### P1-3. 建立真正的精度评估链路

当前输出只有 pre/post 同 run 轨迹，不足以证明绝对精度。请至少完成以下一项，并优先使用已有真值/评估工具：

1. 找到 Retail Street 的官方轨迹、控制点或已有 ground truth，确认时间戳、坐标系和单位；
2. 若没有真值，使用独立的闭环/高精度地图/外部定位指标，并说明其误差和独立性；
3. 统一轨迹时间同步、坐标系转换和对齐方法；
4. 保存每条原始轨迹、对齐后轨迹、变换矩阵和评估命令；
5. 同时报告逐 run 结果，不只报告平均值。

**禁止：**

- 用未对齐的起终点距离直接当 ATE；
- 用不同起止时间的轨迹比较 ATE；
- 只选择表现最好的一次 run；
- 把 pre/post 视觉修正量当成精度增益；
- 把 B 自身地图点的重投影残差当成独立精度指标（地图与观测不独立）。

验收：第三方可仅凭归档文件复现 ATE/RPE 表，并清楚知道真值来源、对齐方式和无效 run。

---

## 5. P1：原生 VIO 对比必须公平

### 5.1 统一输入和运行条件

D-B 与原生 VIO 必须使用相同：

- FL2 commit/静态库/可执行文件及 Eigen flags；
- bag 起止时间、图像时间偏移、相机内参和外参；
- IMU/Lidar 参数、Guard 参数；
- QoS、图像传输方式、CPU 亲和性和播放策略；
- 轨迹话题和坐标系；
- 评估区间和对齐方式。

原生 VIO 不应设置 `split.vio_update_en:=false`。D-B 则应明确原生 VIO 关闭，仅保留 B 注入路径，避免双重视觉更新。

### 5.2 输出“差距分解”，不要只报一个总差距

至少分别报告：

1. 原生 LIO-only 与 D LIO-only：适配层/运行稳定性差异；
2. D LIO-only 与 D+B：B 顺序更新的边际作用；
3. 原生 LIO-only 与原生 VIO：完整光度 VIO 的边际作用；
4. D+B 与原生 VIO：最终方案差距；
5. 相同有效帧/共同时间区间下的结果，以及完整区间结果（若不同）。

### 5.3 架构差异必须写进结论

当前 D 不是原生 FL2 完整 VIO 的等价替代：

- B 提供世界点和重投影因子；
- D 在 LIO 后做顺序式 6D 位姿信息更新；
- 默认不更新速度、零偏、重力；
- 不包含原生光度 patch 对齐、视觉地图联合优化及完整 VIO 状态估计；
- 协方差全维更新不等于所有状态名义值都被观测修正。

因此，即使权重标定完成，也不能承诺达到原生 VIO 精度。若 P1 数据表明这是主要差距，再单独立项评估：

- 提交速度/零偏/重力修正及交叉协方差；
- 更好的图像时刻状态与 Lidar 时刻传递；
- 视觉地图/锚点一致性和跨帧管理；
- 完整光度残差或与原生 VIO 更一致的状态更新。

这些属于 P2，不得在 P0 实验有效性未解决前直接大改。

---

## 6. 已固化的 Eigen ABI 修复必须保持

当前 CMake 仅对 FL2 适配目标添加：

`-O3 -march=native -mtune=native -funroll-loops`

以及：

`MP_EN`、`MP_PROC_NUM=4`、`X86_ARCH`

开关：

`FAST_LIVO_SPLIT_FL2_NATIVE_FLAGS`

要求：

1. 不要把这些选项扩散到无关消息/adapter/test 目标；
2. 不要在非 x86_64 平台强制 `-march=native`；
3. 若更换 FL2 构建方式，必须核对双方 `EIGEN_MAX_ALIGN_BYTES`、`EIGEN_MALLOC_ALREADY_ALIGNED` 和实际分配符号；
4. 通用 FL2 与 native FL2 混链时，必须统一 flags 或重新构建一致版本；
5. 保留 install/build 两种 ELF 哈希，strip 导致的差异不得误报为运行中替换。

最终清理版已通过 3 个单元测试和一次短 B 回放，但还没有完成 P0-3/P0-7 的长期稳定性验收。

---

## 7. 建议执行顺序与停止条件

按以下顺序执行，每一步通过后再进入下一步：

1. **版本与进程/domain 审计**：不再发生串扰和哈希误记。
2. **统一回放入口 + 实时录制 + watchdog**：能自动判定 CONTAMINATED/STALLED/INCOMPLETE。
3. **修复 LIO-only image-time relay 配置**：两组 LIO-only 都能稳定进入状态估计。
4. **定位 40 s 停更**：连续 3 次完整轨迹，或给出明确上游阻塞证据。
5. **处理退出 SIGSEGV**：至少完成分类、backtrace 和生命周期修复尝试。
6. **同配置重复性实验**：先 3 次试点，确认波动和运行成本，再决定是否扩到 5 次。
7. **建立真值/独立精度评估**：没有评估指标前停止权重扫描。
8. **原生 LIO/VIO 同口径重复对照**：输出差距分解。
9. 只有证据表明值得时，才进行 P2 状态耦合/视觉地图改造。

出现以下情况应停止实验并报告，而不是继续批跑：

- 再次进入其他任务 domain；
- 出现无法解释的外部 factor；
- 同一配置连续 2 次中途停更；
- 状态发散、非有限值、异常大跳变；
- 实际二进制与预期哈希不符；
- 需要修改主算法才能继续。

---

## 8. 交给下一 agent 的交付物清单

完成后必须提供：

- [ ] 统一回放/分析入口及使用示例；
- [ ] 完整参数、QoS、domain、进程拓扑和二进制哈希 manifest；
- [ ] 每 run 的机器可读有效性状态与原因；
- [ ] 连续 3 次 D LIO-only、D+B 完整轨迹；
- [ ] 原生 LIO-only 完整轨迹及原生 VIO 重复轨迹；
- [ ] 停更问题的根因/修复证据，或明确的上游最小复现；
- [ ] 退出 SIGSEGV 的 backtrace、分类和处理结果；
- [ ] 同配置 run-to-run 离散度表；
- [ ] 真值或独立精度指标、对齐规则、评估命令和逐 run ATE/RPE；
- [ ] D LIO / D+B / native LIO / native VIO 的差距分解表；
- [ ] `git diff --check`、相关单元测试和最终短/长回放结果；
- [ ] `git status` 中本任务改动清单，未 commit、未 staged。

最终汇报必须明确回答：

1. 哪些 run 真正完整有效，哪些被排除及原因；
2. 当前波动是否足以检测视觉更新的精度收益；
3. 有没有真值/独立指标支持“提高精度”；
4. D+B 与原生 VIO 的差距中，多少来自运行/输入差异，多少来自视觉模型和状态耦合；
5. 哪些问题已修复，哪些仍是上游或架构限制。

---

## 9. 可直接发给 D 方案 agent 的最短指令

```text
请阅读并执行 solution_d_fastlivo2/D_REMEDIATION_FOR_ACCURACY_EVAL_20261208.md。
先完成 P0，不要继续扫权重，不要用终点/未对齐 ATE/重投影残差宣称精度提升。
重点：domain 隔离、LIO-only image-time relay、约 40 s 停更、完整轨迹判定、
实时 TUM、实际二进制哈希、SIGINT 后 segv 分类。
只改 solution_d_fastlivo2；不得修改 A/B/C、FL2 或 Super-LIO 主算法；
不得 commit/stage/回滚他人修改，不得 pkill 或清理 /dev/shm。
每一步保留新输出和机器可读摘要；若需改主算法或连续两次无法解释地停更，
停止并提交证据，等待授权。
```
