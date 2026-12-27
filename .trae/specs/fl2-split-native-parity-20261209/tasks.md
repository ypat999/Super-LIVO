# FL2 拆分版与原版严格处理等价 - 实施计划

> 执行原则：先冻结参考实现和输入序列，再逐层对账；先纯 LIO，后 VIO 输入、更新、视觉地图与回写。任何一层未通过，不用下一层或轨迹 ATE 掩盖。每个任务完成后记录命令、ELF/源码哈希、首个失配序号和证据路径。一次只推进一个 ready 项，不并行修改同一共享文件。

## 已确认的初步机制矩阵

| 机制 | 当前事实 | parity 要求 |
|---|---|---|
| 构建基线 | D 指向旧 install 头文件；`FAST_LIVO_HAS_IMAGE_STATE_HOOK` 未定义；native_ws 与 third_party 有 hook | 同一冻结源码、匹配头/库/ELF 和数值编译选项 |
| 图像输入 | 原生 LIO-only 与 D 均收时间戳；完整原生 VIO 收真实图像，D 的 LIO/VIO 分属两条订阅链路 | 按模式复用相同过滤/入队逻辑；完整 VIO 使用同一同步包中的图像并锁步 |
| 调度 | 共用 `sync_packages`，但 ROS 回调到达和处理耗时会改变队列状态；D VIO 异步查历史帧 | 确定性输入、禁止丢帧/重排、VIO 完成前不推进下一相关包 |
| IMU/Guard/LIO | 主体共享，但缺少逐包对账，现有 725/901 行差未定位 | 对每个 sequence 的窗口、Guard、传播、迭代、状态、协方差和地图更新取证 |
| VIO 输入 | D 重建位姿/点云，缺少完整 `_pv_list`、体素八叉树查询上下文及共享视觉地图 | 无损传递或按需证明等价的查询；禁止历史插值和代理替代 |
| VIO 后状态 | D 在自己的 mapper/VIOManager 中更新，结果不回写 LIO；原版本地更新共享 `_state` 和协方差 | 完整结果回写，并恢复 TD/latest-EKF/视觉地图等全部后续依赖 |
| 输出 | pre/post/vio 的 stamp、origin 和语义曾混用；异步缺失通过匹配掩盖 | 同 sequence/stamp/坐标系/字段直接比较，不做最近邻补齐 |

## Task 1: 冻结 FL2 参考源码、构建与配置契约

- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 重新读取并记录 `third_party/FAST-LIVO2-ROS2`、D split、实验脚本和 launch 的当前哈希/差异；不回滚其他 Agent 修改。若目标文件在实施期间变化，暂停并重新核对所有权。
  - 在 `/home/ywj/slam_data/output/d_unified_abc_20261208/parity/` 下建立新的独立 native/split 构建目录，禁止继续混用 `solution_d_fastlivo2/ws/install/fast_livo` 旧头/库。
  - 从同一 FL2 源码构建 `fastlivo_mapping`、`fl2_lio_node`、`fl2_vio_node` 和诊断/测试目标；核对 `-O3 -march=native -mtune=native -funroll-loops`、`X86_ARCH`、`MP_EN/MP_PROC_NUM`、Eigen 分配宏及依赖。
  - 固定 Retail 参数、camera blackboard、外参、`img_time_offset`、Guard、QoS、bag 和 ROS 环境；区分 `vio_update_en=false` 的 LIVO 切包与 `ONLY_LIO`。
  - 保存实际 compile commands、链接库、ELF SHA-256 和解析后的参数；修复 hook 检测的包含路径，但不把“hook 出现”误当作完整 VIO parity。
- **Acceptance Criteria Addressed**: AC-1, AC-8
- **Test Requirements**:
  - `rule` TR-1.1: native、LIO、VIO 的 FL2 核心源码哈希和编译定义一致，实际 linked library 路径与 manifest 相符；无旧 install 头/库混用，无 `SOURCE_BINARY_MISMATCH`。
  - `rule` TR-1.2: 对同一配置生成逐键差异表，所有差异仅限节点名、话题 remap、锁步/诊断开关及已批准的拓扑项；任何算法、时间、Guard、外参或噪声差异均为零或有明确修复记录。
  - `rule` TR-1.3: 三个目标在 source ROS + 对应 install 环境后启动无链接错误，ELF 哈希写入 manifest。
- **Notes**: 当前 FL2 HEAD 为 `248c35c4…`，但工作树并非 clean，不能只记录 Git HEAD。2026-12-09 的 ABI 探针证明本主机不能使用原 `-march=native` 构建链接系统 PCL：Eigen 32 字节对齐与 PCL 16 字节 ABI 不兼容。后续 parity 统一使用 `parity/ws_generic`、`FL2_ENABLE_NATIVE_ARCH=OFF`、`FAST_LIVO_SPLIT_FL2_NATIVE_FLAGS=OFF`；开关默认 ON 以保留非 parity 原行为。所有旧 `parity/ws` 数值证据来自有崩溃风险的 native 构建，不与 generic ELF 混用。
- **2026-12-09 17:30 基线更新（R2 复核）**: D 已将 parity tracing/同步 hook 提交为 `78a7fa1c80e6e6f0c53b726261923950b2cb7477`（父提交 `248c35c`），工作树相对该提交无已跟踪修改，仅有若干未跟踪配置/脚本。`ws_generic/install/fast_livo/include/LIVMapper.h`、`vio.h` 与当前源码逐字节一致（sha256 `deb557ad…`、`f13863dc…`），`liblaser_mapping.a` 时间 16:14 晚于 `LIVMapper.cpp` 16:13；`fastlivo_mapping` 为 16:24。R2 的 split 在全新 `parity/ws_r2` 中基于该 FL2 构建成功（lio/vio ELF sha256 `41da5e9f…`、`0b86ecf9…`），现有 `test_split_types/test_depth_service/test_rgb_map_accumulator/test_vio_match` 4/4 通过。构建/哈希证据：`/home/ywj/slam_data/output/d_unified_abc_20261208/parity/r2_20261209/`。注意：Task 1 的“同一冻结源码”现在必须明确改为 `78a7fa1`（含 parity 观测/hook），不能继续引用上午的 `248c35c` 作为最终基线；最终交付前若再有提交需重新冻结并全量重建。

## Task 2: 定义统一 sequence、状态摘要和逐包比较器

- **Status**: `completed`（初版；体素/视觉地图摘要与 odom 关联仍需在 Task 4/5 补齐）
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 在 `LIVMapper` 适配边界增加可关闭的 parity trace，覆盖 `recv`、图像过滤、`sync`、`guard`、`processImu`、`handleLIO`、`handleVIO`、`processFrame` 输入/返回、odom 和 recorder。
  - 为每个包记录 run-local sequence、原始输入时间戳、`lio_vio_flg`、`last_lio_update_time`、`lio_time/vio_time`、IMU 区间与数量、点数量、Guard 输入/结果和跳过原因。
  - 对 `StatesGroup` 全字段及 19×19 covariance 使用无损 double 快照；为 `_pv_list`、体素节点和视觉地图定义确定性摘要（数量、键、结构/层、关键字段及遍历顺序），同时保留必要的原始字段 diff。
  - 实现独立 Python 比较器：先按 sequence 和有效时间对齐，再比较集合与字段；首个失配即定位阶段，不做最近邻插值、不忽略多余/缺失包。
  - 统一 pre/post/vio 输出元数据中的 IMU/LiDAR origin、header stamp 和算法状态时刻。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-4, AC-5, AC-8
- **Test Requirements**:
  - `rule` TR-2.1: 对同一状态序列化两次可无损往返，19×19 协方差和全部状态字段逐 double 相等；摘要对字段变化、节点增删和顺序变化至少能报告具体差异。
  - `rule` TR-2.2: 比较器在人工删除一条 sequence、修改一个时间戳和修改一个协方差元素时分别报告 `MISSING_SEQUENCE`、`TIME_MISMATCH`、`STATE_FIELD_MISMATCH`，且不会用相邻记录补齐。
  - `rule` TR-2.3: 关闭 trace 时除少量分支判断外不改变算法调用；trace 不修改状态、地图、随机源或图像数据。
- **Notes**: 摘要用于定位，不能替代关键字段的无损比较；浮点遍历顺序必须固定，不能用无序 map 的直接 hash 作为唯一证据。

## Task 3: 实现确定性逐包输入与背压控制

- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 在现有 runner 外增加 parity 专用投递模式，按 bag 原始顺序投递 LiDAR/IMU/图像，并支持低速、单扫描、单同步包和等待处理完成后继续。
  - 为输入消息记录原始序号、时间戳和内容哈希；保留原版 callback 的重复、回退、最小间隔和首帧过滤，不预先“清洗”这些消息。
  - 通过处理完成/等待更多输入的状态形成背压，避免 rosbag 队列因 CPU 或大图传输溢出；不得通过丢帧、跳包或改写时间戳追赶播放进度。
  - 每次回放重新选择空闲 domain，保存 QoS、播放速率、门闸超时和进程组；只清理本任务 PID/PGID。
- **Acceptance Criteria Addressed**: AC-2, AC-7
- **Test Requirements**:
  - `rule` TR-3.1: 短窗原始输入清单与 bag 顺序一致；同配置两次运行的输入哈希序列完全相同。
  - `rule` TR-3.2: 人为延迟处理时，门闸只等待而不丢弃输入；若超过显式超时，run 标记 `PARITY_BLOCKED` 并保留正在等待的 sequence，不继续产生“成功”结果。
  - `rule` TR-3.3: 向受控输入注入重复/回退图像时，原版与拆分版在同一 sequence 给出相同接受/拒绝原因。
- **Notes**: 已新增共享 `parity.direct_bag` 原始 CDR 有序直驱、topic 过滤、逐消息 SHA-256、区间 manifest 和 EOF 队列排空；`--input-mode direct` 不启动 rosbag。2026-12-09 8 秒窗（bag 录制时间 `[origin,origin+8s)`）1802 条消息在 native/split 均通过独立清单校验；“缺包才喂一条”和“全窗口预载”两种调度的 native 536 事件完全相同，故此前关于 newest-time 可见性导致 0.14 m 的怀疑已被实验否定。全窗口预载仍只用于有限窗口；Retail 全量需改成分段/水位背压，不能无界累积图像。TR-3.2/3.3 故障注入尚未完成，因此 Task 3 暂留 `in_progress`。
- **2026-12-09 R2 输入证据**: 新生成 `input_manifests/window25.jsonl`（25 s、5566 条、ordered CDR sha256 `572ace1c…`），`r2vn025`/`r2vd025` 的 `stage=bag` 事件均按 1..5566 连续，topic/sha256/bag_timestamp_ns 全部匹配，done `next_index=5566`，两侧 `input_verify.json=PASS`。这扩展了 TR-3.1 的输入顺序/哈希覆盖；TR-3.2 背压超时仍未做。**TR-3.3 已于 2026-12-09 完成（PASS）**：变异 bag `faults/image_reorder_8s`（1802 原始 + 3 完全重复 + 3 回退旧图）在 `fault_native_img001`/`fault_split_img001` 均为 1808/1808 输入、536/536 事件；两侧各记录 3 次 `image loop back`、3 次重复时间戳在 `Get image` 前静默拒绝、0 次 too-close；state/propagat/cov/PV/voxel 全部无差异，报告 `faults/image_reorder_8s/tr33_report.json`。
- **2026-12-09 TR-3.2 负例发现（真实 fail-open，已在 parity 校验器拦截）**: `faults/imu_cut_8s`（4 s 后丢弃全部 IMU，保留 LiDAR/图像）在 `fault_native_imucut001` 于 sequence 80 停止 sync，但 FL2 direct EOF 逻辑仍写 `status=COMPLETE, reason=bag_eof_and_sync_quiescent, next_index=972, remaining_lidar=40, remaining_image=40`。runner 仅因轨迹未到窗口末尾标 `INCOMPLETE`，并非由“未处理 LiDAR”直接判失败。已修改 parity `verify_direct_inputs.py`：done 中 `remaining_lidar != 0` 或缺失即 `UNPROCESSED_LIDAR_AT_EOF`，该负例现在 rc=1/FAIL；正常 `r2vn025`（remaining_lidar=0）回归 PASS。**仍需 D/FL2 在直接回放完成条件中修复**：EOF+队列静止只有在无剩余 LiDAR（及明确允许的末尾图像/少量 IMU）时才能 COMPLETE，否则应 `BLOCKED/PARITY_FAILED` 并保留 sequence；不能仅靠离线校验器。另 `bag_input_manifest.py` 已改为自动发现唯一 `*.db3`，不再硬编码 `Retail_Street.db3`。
- **2026-12-10 EOF fail-closed 最小修正与实测**: 共享 FL2 `LIVMapper.cpp` 的 direct EOF 分支现在在队列连续静止后检查 `lidar_pushed` 及 LiDAR 原始/时间队列；若仍有未完成 LiDAR，写 `BLOCKED/unprocessed_lidar_at_eof`，不再无条件 COMPLETE。该检查仅在 `parity_direct_enabled_` 分支生效，正常末尾允许的图像/IMU 残留策略未改。独立 `ws_eoffix`（ELF `95b1f5ab…`，MP=1 + 图像 footprint 守卫）运行同一 `faults/imu_cut_8s`：`fault_native_imucut_eoffix001` 为 BLOCKED、remaining_lidar=40、runner rc=2、validity INCOMPLETE，报告 `runs/fault_native_imucut_eoffix001/tr32_eof_fail_closed_report.json`。正常 8 s `r2n_eoffix_normal001` 为 VALID/COMPLETE、1802/1802 输入、remaining_lidar=0；与同守卫同 MP=1 的 `guardFinalA001` 共同 694 events 比较，state/propagat/cov 最大差 0。注意：与旧 `r2n001`（无守卫/不同 MP）的 TUM 有 mm 级差异，**不能**用作 EOF 改动的数值回归；已改用同构建共同前缀。D split 侧回归已在独立 `ws_eoffix_split` 完成：构建及 4/4 现有测试通过，`fl2_lio_node=b1ba042e2fdfda673f246c52ce99e5bde6872aa78417dc2716855cdebd1a750a`、`fl2_vio_node=51ba83c7e073ca1b0b12524b765f569235a419c15d314c4c4d3e9d9fac01b18b`。有效负例 `fault_split_imucut_eoffix002` 与 native 同样在 sequence 80 BLOCKED，`next_index=accepted=972`、remaining_lidar=40、remaining_image=40，runner rc=2/INCOMPLETE，报告 `runs/fault_split_imucut_eoffix002/tr32_split_eof_fail_closed_report.json`；初次 `fault_split_imucut_eoffix001` 因脚本在 `COMMON` 固化后才改 `BAG`，实际回放了正常 Retail（VALID、remaining_lidar=0），该误配置目录保留，不能作为负例。正常 `r2vd_eoffix_normal001` 为 VALID/COMPLETE、1802/1802 输入、remaining_lidar=0，与 `r2n_eoffix_normal001` 的 694/694 events 首失配为 null、状态/传播/协方差 bit-identical ratio=1.0，pre TUM 59/59 最大差 `4.3298697960381105e-15`、post 最大差 0；报告 `runs/compare_r2n_eoffix_vs_r2vd_eoffix_normal001_trace.json` 及对应 TUM 文件。EOF 的“剩余 LiDAR 却 COMPLETE”在 native/split 均已闭环，但 TR-3.2 的处理停顿/门闸超时和 TR-6.3 的 ack 故障仍未全部覆盖。另经当前源码静态核查，`LIVMapper::run()` 的 `if (!fed && !parity_direct_eof_)` 超时分支实际不可达：`parityDirectPump()` 返回 `false` 的路径要么已有 EOF（L716），要么在窗口结束/消息耗尽时立即把 `parity_direct_eof_=true`（L757–767）；成功投递则返回 `true`。因此 `direct_stall_timeout` 目前不能检测同步处理或 RPC 本身长时间不返回，需要独立的“最后处理进度/sequence”看门狗及显式 BLOCKED 状态；runner odom watchdog 只能作为外部兜底，不能替代该项验收。

## Task 4: 闭环纯 LIO 逐包等价

- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 用 `split.vio_update_en=false` 的原生节点作为 LIO 参考，与 `fl2_lio_node` 在同一 LIVO 图像时间切包模式下运行；禁止用 `ONLY_LIO` 或异步 pose 匹配替代。
  - 先跑包含初始化和若干 LIO/VIO 交替切包的短窗，逐层比较 sync、Guard、IMU 传播、去畸变、LIO residual/迭代、状态、协方差、`_pv_list`、体素地图和 odom。
  - 对 725/901 的既有差异逐包归因到未投递、callback 过滤、等待 IMU/LiDAR、Guard、处理超时或记录缺失；只修复被证据确认的拆分边界差异。
  - 每修复一层就重跑同一短窗，直到所有已执行 sequence 通过，再扩大窗口；不得同步调整 Guard 或 LIO 参数。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-7
- **Test Requirements**:
  - `rule` TR-4.1: 验证窗口内输入、sync、Guard、IMU 区间和接受/跳过 sequence 完全一致，无缺失或额外 LIO 包。
  - `rule` TR-4.2: 状态与协方差满足 spec AC-3 的逐字段容差；`_pv_list` 和体素地图结构/更新一致，odom 与 trace sequence 一一对应。
  - `rule` TR-4.3: 连续两次同输入运行通过同一检查，报告最大绝对差、首个分歧和覆盖计数；ATE 仅作附加信息。
- **Notes**: 若发现差异来自共享 FL2 本身的非确定性（例如 OpenMP 归约），先固定线程/调度并记录，不能仅在 D 侧打补丁。2026-12-09 已定位并修复阻塞性的构建/生命周期问题：`-march=native` 使本工程 `EIGEN_MAX_ALIGN_BYTES=32`，而系统 PCL 按 16 字节 ABI 构建；独立 `pcl_alloc_probe` 默认 flags 通过、native 第一轮析构即 SIGSEGV。新增默认 ON 的 `FL2_ENABLE_NATIVE_ARCH` 与 split `FAST_LIVO_SPLIT_FL2_NATIVE_FLAGS` 开关，parity 使用全新 `parity/ws_generic` 并两侧同时 OFF；`VIOManager::visual_submap` 类内初始化为 `nullptr`，修复 `vio_update_en=false` 跳过 `initializeVIO()` 后的未初始化 delete。8 秒窗最终证据 `n_gen004`/`d_gen005`：两者 `status=VALID`、`reasons=[]`、launch exit 0；1802/1802 输入，536/536 唯一事件，state/19×19 covariance/PV/去畸变/真实体素 octree+plane+temp points/odom-sequence 哈希均无失配，pre/post TUM 各 59/59，post 最大差 0、pre 最大差 `5.995204332975845e-15`。`d_gen002`/`d_gen003` 在新增地图摘要前逐字段完全一致；`d_gen005` 与 `n_gen004` 的 domain 分别为 201/202。地图摘要初次假差异来自非平面节点未赋值的 `x/y_normal_`，已仅在 `is_plane_` 时纳入哈希；真实 `voxelmap_manager->voxel_map_` 末帧为 2941 个顶层 key，此前误用的 `LIVMapper::voxel_map` 始终为空。比较器 7 项合成测试和 split 4 项单元测试通过。仍未完成：更长/全量窗口、TR-3.3 故障注入、全字段 odom covariance/输出图像与 PCD parity，以及 VIO，因此 Task 4 保持 `in_progress`，不能把该 8 秒结果扩大称为完整 LIVO/Retail PASS。
- **2026-12-09 R2 复跑（当前 `78a7fa1` + 当前 D）**: `r2n001`（native，`ws_generic`）vs `r2d001`（split，`ws_r2`）均 `VALID/reasons=[]`；1802/1802 输入、536/536 trace 事件配对无首个失配；pre/post TUM 59/59，post 最大差 0，pre 最大差 `5.995204332975845e-15`。证据：`runs/pair_summary_r2n001_vs_r2d001.json`、`runs/compare_r2n001_vs_r2d001_trace.json`。parity 的 `verify_pair.py` 已改为按 pair 写报告，不再覆盖固定 `compare_final_*`，并在两侧存在时比较 vio.tum。

## Task 5: 设计并实现无损 VIO 上下文协议

- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 4
- **Description**:
  - 在 `fast_livo_split_msgs` 或明确的 parity 专用消息/共享传输中定义带 schema、sequence 和校验的上下文；不复用信息不足的普通 `LioFrame` 冒充完整等价。
  - 传递当前 VIO 包图像及预处理结果、时间、完整状态/协方差、`state_propagat`、`_pv_list`、所需相机/外参/TD/exposure 配置和体素平面查询上下文。
  - 体素地图先实现“完整结构快照”正确性基线：包括 key、octree 层级/子节点、平面参数、点方差及 `find_correspond` 所需字段；保持节点身份/遍历语义。若改为按需查询，必须有与完整快照的对照证明。
  - 定义 VIO 结果协议：完整 `_state`、covariance、TD pending、exposure、latest-EKF 相关值、视觉地图变更/快照、输出所需图像与帧上下文，以及成功/失败状态。
  - 所有浮点字段无损编码；明确所有权、生命周期、版本和大小限制。大图/地图传输允许慢，但不允许截断或降精。
- **Acceptance Criteria Addressed**: AC-1, AC-4, AC-5, AC-8
- **Test Requirements**:
  - `rule` TR-5.1: 合成覆盖空节点、非平面节点、多层叶子、非有限守卫之外的合法值和全部 `pointWithVar` 字段的序列化往返测试通过；double 位模式保持，树形和 key 一致。
  - `rule` TR-5.2: 对同一真实 LIO 快照，原生 `find_correspond` 与拆分重建上下文在所有被查询 key/坐标上返回同层、同平面字段和同 `pointWithVar`；记录查询集合和结果哈希。
  - `rule` TR-5.3: schema 不匹配、消息截断、非有限字段或校验失败会拒绝本次 VIO 并报告 sequence，绝不静默使用默认协方差/空地图。
- **Notes**: 视觉地图包含图像金字塔、patch 和观测对象，不能只传点坐标；Task 7 单独处理其连续性。2026-12-09 已新增 `ProcessVioFrame.srv`、`VioParityVoxel.msg` 和 `vio_parity_codec.hpp`：传输 25 维状态、361 维 covariance、全部 `pointWithVar` 字段、RS 量及 LIO octree 的 key/层/子节点/center/normal/d/radius/6×6 plane variance；服务端递归重建查询树。真实 8 秒窗口中每帧 `pv_sha256`、`voxel_sha256` 与原生一致，且最终 state/cov 逐位一致。尚未完成 TR-5.1 合成往返、TR-5.2 查询集合级证明、TR-5.3 畸形消息负例；schema/sequence 校验已有基础实现，但不能视为故障验收。
- **2026-12-09 R2 独立证据**: 新增 parity 侧独立探针 `r2_20261209/codec_roundtrip_probe.cpp`（用 `compile_commands.json` 的真实 FL2 include/ABI 编译，未改 D）：25 维 state + 361 covariance、两个 `pointWithVar` 的全部字段、4 节点三层 octree（含非平面/平面节点）编码→解码后 double 位模式逐位一致；截断子树与重复顶层 key 均被拒绝，`ROUNDTRIP_FAILURES=0`。这覆盖 TR-5.1 的合成部分，但**不替代** TR-5.2 的真实查询集合证明。
- **2026-12-09 TR-5.2 合成查询级证据**: `r2_20261209/voxel_query_probe.cpp` 对含 8 octant、缺失叶子、未初始化节点和 layer limit 的树编码→重建，用 54 个查询点覆盖中心 `>`/`<=` 边界、octant 两侧、层界与图外坐标；原生与重建树的 `find_correspond` 返回路径完全相同，返回节点的 layer/max_layer/init/center/is_plane/center/normal/d/radius/36 plane_var 全部相等，`VOXEL_QUERY_FAILURES=0 QUERIES=54`（`voxel_query_probe.log`）。真实运行查询坐标集合的记录/对照仍未完成。
- **2026-12-09 D 修复确认**: D 已在 19:29 更新 codec，加入 state/cov/PV/voxel 有限性、树层/尺寸/key/max_layer 校验与失败时保留前一地图；新增 `test_vio_parity_codec.cpp`（含上述负例），当前构建运行 `PARITY_CODEC_FAILURES=0`。`fl2_vio_node.cpp` 也已加入 `req.sequence != expected_parity_sequence_+1` 的拒绝逻辑。此前 R2 的 D-1/D-2 正常请求校验缺口在当前版本已闭合，待补运行时重复/乱序 response 与节点退出端到端负例。
- **R2 发现（需 D 修复，TR-5.3 未通过）**: `decodeCovariance()`（`vio_parity_codec.hpp` L60–70）只校验长度，不校验 `cov.allFinite()`；`decodeState()` L44–49 的 `cov.allFinite()` 在协方差解码**之前**执行，查的是旧默认值；`decodePv()` L125–157 也不检查任何点字段有限性。独立探针 `r2_20261209/protocol_probe.cpp` 实测：含 NaN 的 361 维 covariance 与 `pv_point_b[0]=NaN` 均 `ok=1` 被接受（`NONFINITE_ACCEPTED_COUNT=2`，日志 `protocol_probe.log`）。此外 `handleParityRequest()`（`fl2_vio_node.cpp` L266–292）不检查 `req.sequence` 的单调/重复/乱序（仅回显），sequence fail-closed 只在 LIO client 侧核对响应。需 D 在请求进入 `processFrame` 前拒绝非有限 state/cov/PV/RS/体素数值，并在 VIO server 侧维护 expected sequence，重复/乱序/跳号返回 `ok=false`。
- **2026-12-10 复核更新（D-1 codec 缺口已闭合，运行时负例仍待补）**: 当前 codec 与 server 已加入上述有限性、长度、树层/尺寸和 sequence 校验。独立 `protocol_probe.cpp` 重编译后实测 NaN state/cov/PV 与短 covariance 均拒绝，输出 `NONFINITE_OR_MALFORMED_ACCEPTED_COUNT=0 REJECTED_COUNT=4`（`r2_20261209/protocol_probe_after_fix.log`）；此前 `PARITY_CODEC_FAILURES=0`。server 在 `expected_parity_sequence_ + 1` 不匹配时返回错误，LIO 对错误 response sequence 抛异常。TR-5.3 的合成/协议部分转为 PASS；TR-6.3 的重复/乱序 response、ack 超时和运行时重复/跳号请求仍需端到端证据，不能合并宣称通过。
- **2026-12-10 sequence 故障实测**: 复用 `fault_vio_response_stale001/first_request.cdr` 的真实合法首帧，在独立 domain/CPU 8–11 启动真实 VIO：seq=1 `ok=true`，随后重复 seq=1 与跳号 seq=3 均 `ok=false`，错误分别为 `unexpected VIO sequence=1, expected=2`、`... sequence=3, expected=2`；报告 `runs/fault_vio_request_sequence002/tr53_sequence_request_report.json`。另用只篡改 response sequence 的假服务验证 LIO fail-closed：`fault_vio_response_stale001` 首个请求 seq=1 返回 ok=true/response seq=0，LIO 抛 `VIO parity RPC invalid response sequence=1`，runner rc=2、validity `INCOMPLETE`，报告 `runs/fault_vio_response_stale001/tr63_wrong_sequence_response_report.json`。这覆盖 server 重复/跳号请求和 LIO stale response；`fault_vio_response_future001`（ok=true、response seq=req+1）也实测触发同一 `invalid response sequence=1`、runner rc=2/INCOMPLETE。ack 超时、重复/迟到 response 仍单列，不扩大为 TR-6.3 全项 PASS。

## Task 6: 将异步 VIO 改为单次同步锁步调用并回写共享状态

- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 5
- **Description**:
  - 在 LIO 的 VIO 包处理点构造与原版 `handleVIO()` 相同的前置上下文，按 sequence 发送给 VIO，并阻塞等待对应结果；在结果返回前不调用下一次 `sync_packages`。
  - VIO 节点移除 parity 路径中的历史位姿查找、插值、scan 复用、协方差默认重置和代理点云生成，直接使用该 sequence 的上下文调用同一个 `VIOManager::processFrame()`。
  - LIO 收到结果后恢复完整 `_state`/`state_propagat`/covariance 及其他已识别可变字段，再执行原版 TD、`latest_ekf_*`、odom、publish、fout 和清理顺序。
  - 图像只来自当前 VIO 包；保持原版首帧图像过滤、去畸变、resize、时间偏移和 `_first_lidar_time`。现有异步模式保留为显式 `async`，不得与 `native-parity` 混用。
  - 对 ack 超时、节点退出、重复/乱序 response 实现 fail-closed。
- **Acceptance Criteria Addressed**: AC-2, AC-4, AC-5, AC-7
- **Test Requirements**:
  - `rule` TR-6.1: 时间线证明第 n 个 LIO → 第 n 个 VIO 输入 → processFrame → 结果回写 → 第 n+1 个相关同步包严格有序，无插值/复用/额外图像。
  - `rule` TR-6.2: 在首个 VIO、连续 VIO/LIO 交替和 TD 更新后，输入状态、图像、`_pv_list` 和平面查询结果与原生一致；返回后的状态/协方差及 latest-EKF 字段满足 AC-5。
  - `rule` TR-6.3: 延迟/丢失 ack、重复 response 和 VIO 提前退出均使当前 run 在对应 sequence 失败或阻塞，不发生 LIO 独自继续并被记为等价。
- **Notes**: 若完整视觉地图尚在 Task 7 实现，可先在首个 VIO 前的空地图窗口验证 Task 6，但不得据此宣称完整 LIVO parity。2026-12-09 `d_native_parity` 已打通同步 RPC：LIO 在原版 `processFrame()` 位置阻塞等待，aux spin 保证 response 完成，回写 state/state_propagat/covariance/TD；默认异步路径保持不变。修复了三个正常流程问题：VIO server 误判为 LIO client 而未加载相机；launch 在 direct 图像模式下未启动 VIO；跳过 `publish_frame_world()` 时漏掉 `pcl_w_wait_pub` 清空门闸，导致同一图像序列被额外处理一次。最终 8 秒证据：native `vpn004` vs split `vp010` 均 `VALID`、1802/1802 输入、694/694 trace 事件配对，state/19×19 covariance 全部逐位相等（max abs diff 0），pre/post TUM 59/59，post 差 0、pre 最大差 `4.3298697960381105e-15`；同版本 split `vp010`/`vp011` 694/694 逐位复现。LIO-only 回归 `n_gen004` vs `d_gen007` 536/536 PASS、post TUM 差 0。TR-6.3 的超时/重复 response/节点退出故障测试仍未做，图像/彩色点云发布也未 parity。
- **2026-12-09 R2 复跑**: `r2vn001`（native）vs `r2vd001`（split）1802/1802 输入、694/694 事件、pre/post TUM 59/59，post 差 0、pre 最大差 `4.3298697960381105e-15`；窗口含 79 个 `vio_before/vio_after`、59 个 `lio_after` 和多次 Guard skip，并非仅首个空地图 VIO。补录 `r2vd002` 显式订阅 `/vio/odom_lidar`：58/58 与 `r2vn001/vio.tum` 匹配，最大差 **0.0**（`runs/compare_r2vn001_vs_r2vd002_tum_vio.json`）。说明此前 `tum_vio=MISSING` 只是 `d_native_parity` 默认 recorder 未包含 vio 话题，不是未发布。仍缺：ack 超时/重复/乱序/节点退出负例，以及 LIO 侧 response 非有限值的解码校验（与 Task 5 R2 同源）。
- **2026-12-09 R2 25 秒扩展**: `r2vn025` vs `r2vd025`，输入清单 `input_manifests/window25.jsonl`（5566 条，ordered CDR sha256 `572ace1c…`），两侧 5566/5566、2174/2174 trace 事件配对无首个失配；pre/post TUM 187/187，post 最大差 0，pre 最大差 `7.105427357601002e-15`；post 轨迹约 9.01 m、max step 0.209 m，已脱离 8 秒近静止初始化段。两侧 `VALID/reasons=[]`，峰值内存远低于 23 GiB。报告：`runs/pair_summary_r2vn025_vs_r2vd025.json`。已核查 `compare_trace.py` L87–143：逐事件比较标量、`pv_sha256`、`undistort_sha256`、`voxel_sha256`、`odom_lidar_sha256`，并对 `state`/`propagat` 的 rot(9)/pos/vel/bias_g/bias_a/gravity/inv_expo/cov(361) 逐元素按 AC-3 容差比较。该 25 秒报告 `max_abs_diff` 全为 0，`bit_identical.ratio` 全为 **1.0**（含 cov），不是仅事件数相等。**仍限制**：PV/体素/odom 目前是确定性 SHA-256 摘要而非逐字段 diff；视觉地图（VIO 进程内 feat_map/观测/patch）尚无对象级摘要；odom 消息的完整 covariance 与图像/PCD 输出未比较。
- **2026-12-09 全量与 seq584 异常**: 全量 `r2vnfull001`（native，ELF `513b550b…`）与 `fixdfull001`（split，ELF `9639a6f7…`）均完成 30157/30157 输入、2707 sequence、`remaining_lidar=0`，`input_manifests/full.jsonl` 的 ordered CDR sha256 `fd79c63b…`，两侧 `input_verify.json=PASS`。`compare_trace.py` 对完整 11850 个事件判 **FAIL**：首个失配 seq584 `vio_after` `state.rot[0]`，native `0.7868678468620327` vs split `0.7868678517660047`，`|Δ|=4.904e-9`；seq584 `vio_before` 全部相同。共同后缀最大差 rot `0.010053`、pos `0.08554 m`、vel `0.23450 m/s`、cov `1.062e-4`。**同 ELF native-native 也在 seq584 不复现**，故不能归因于 D RPC。
- **2026-12-10 seq584 根因与守卫验证**: 同 ELF/MP=1 的 `allA001`/`allB001` 逐点证据表明，80 个视觉点中只有 i=76 的 z 不同；排除它后 79 点 `clean_z_sha/clean_h_sha` 完全相同。该点 `search_level=2`，level3 实际 `scale=32`，patch 的插值/梯度 tap 到 `r=512,c=640`（图像 512×640），发生越界读。共享 FL2 已加默认 OFF 的 `FL2_PARITY_GUARD_VIO_IMAGE_FOOTPRINT` 实验开关（按实际 scale 跳过非法点并清零本轮 z/H 行）。同 ELF `5d125909…` 的 `guardFinalA001`/`guardFinalB001` 均 VALID，34 s 内 2959/2959 事件、全状态/协方差 `max_abs_diff=0`、bit-identical ratio=1.0。报告：`compare_guardFinalA_vs_B_trace.json`、`points_allA_vs_allB_seq584.json`。同一 FL2 库构建的 `guardFinalA001`（native）vs `guardSplitA001`（split）也在 34 s 通过：7571/7571 输入、2959/2959 事件、状态/协方差最大差 0，pre/post TUM 252/252（post 0，pre `7.883e-15`）。**全量守卫回归也已通过**：`guardFullN001` vs `guardFullD001` 均 VALID、30157/30157 输入、11850/11850 事件、全状态及 8,555,700 个 covariance 元素 bit-identical；pre/post TUM 1023/1023（post 0，pre `7.994e-15`），报告 `runs/pair_summary_guardFullN001_vs_guardFullD001.json`。**这不是已批准的最终算法修复**：全量证据是 MP=1 + 实验守卫/诊断构建；默认 MP=4 的同守卫 34 s 重复性也已通过（`guardMP4A001`/`guardMP4B001`，2959/2959 events、全状态/cov 最大差 0），但尚不能替代默认 MP=4 全量回归。跳过点语义、inverse/update 建点路径仍待确认，全量 `vio.tum` 已由 `guardFullDVio001` 显式补录并通过：1022/1022、最大差 0，trace 再次 11850/11850 PASS；默认 recorder 仍未包含 vio。视觉地图/图像/PCD/故障负例未闭环。原 `r2vnfull001` 已确认 `VALID/CLEAN_EXIT`、30157/30157 输入且 `remaining_lidar=0`，但其 seq584 数值失配仍成立。Task 6/7/9 不得据此标 completed，也不得宣称 AC 全部通过。详见 `ANOMALY_full_seq584.md` 与 `ISSUES_FOR_D_AGENT.md` D-8。

- **2026-12-10 默认 MP=4 全量正常路径通过（`coord_full002`）**: 当前 `ws_coord_20261210`、始终生效的 VIO 图像足迹边界与视觉摘要构建下，native/split 均 VALID/CLEAN_EXIT，30157/30157 输入、2707 sequence、remaining_lidar=0，input verify PASS；11850/11850 events、全状态与 8,555,700 个 covariance 元素 bit-identical，post 1023/1023、vio 1022/1022 最大差 0，1022/1022 视觉摘要一致。8 秒 `co002` 另验证 58/58 图像 raw+semantic、117/117 点云 x/y/z/rgb 等语义一致，raw padding 单列。报告：`parity/runs/pair_summary_coord_full002.json`、`compare_coord_full002_trace.json`、`compare_coord_full002_visual_digests.json`、`compare_co002_outputs.json`。**边界**：非预载单 pending direct，不是高/低水位；全量未逐消息比较图像/点云；无 ASan；完整故障矩阵、TD 专门长窗和最终独立复核未完成。因此 Task 6 可记正常全量状态闭环，但 Task 7/8/9/10 仍不能整体标 completed。
- **2026-12-10 ack 停滞与旧 response 实测**: `fault_vio_ack_hold001` 在第 5 个真实 RPC 进入服务处理后挂起响应，已有 pre/post 轨迹均停止增长；30 s 停滞看门狗将 validity 判为 INCOMPLETE/`STALL:pre.tum`、`STALL:post.tum`，runner rc=2，最后未闭合的视觉处理为 trace seq18 `vio_before`（注意：`vio_after` 也可能在 `handleVIO()` 的 no-point 提前返回路径记录，不能把所有 before/after 对数当作 RPC 次数），报告 `runs/fault_vio_ack_hold001/tr63_ack_hold_report.json`。这证明运行中 ack 不返回时不会继续产生成功轨迹，但属于 **runner odom watchdog 终止**，不是 LIO 内部 10 分钟 RPC timeout，也不是 `PARITY_BLOCKED`。`fault_vio_response_stale002` 让第 1 个 RPC 正常返回，第 2 个 RPC（req seq=2）故意返回 seq=1；LIO 立即抛 `VIO parity RPC invalid response sequence=2`，runner rc=2/INCOMPLETE，报告 `runs/fault_vio_response_stale002/tr63_wrong_sequence_response_report.json`。TR-6.3 已覆盖 VIO 提前退出、请求重复/跳号、stale/future/旧序号 response 和 ack 长时间不返回；尚待精确补测传输层重复/迟到 response 与 LIO 自身 RPC 超时阈值，因此 Task 6 仍不标 completed。

## Task 7: 保持视觉地图与 VIO 内部跨帧状态等价

- **Status**: `in_progress`（8 秒及默认 MP=4 全量摘要一致；重复运行/关闭开销/TD 专项未完成）
- **Priority**: high
- **Depends On**: Task 6
- **Description**:
  - 逐字段盘点 `VIOManager` 中跨帧读取/修改的 `feat_map`、`sub_feat_map`、`retrieve_voxel_points`、`visual_submap`、当前/参考 Frame、`grid_num/map_dist`、exposure、TD、frame_count 及其他相关缓存。
  - 首选让 VIO 进程持续持有同一份视觉地图，只在每包接收 LIO 平面上下文并返回 LIO 必需的标量/状态；若需回传视觉快照，则完整恢复下一包所需对象和观测/patch 所有权。
  - 对新增 VisualPoint/Feature、观测追加、删除 key、normal/ref_patch/is_converged、patch mean 和 exposure 更新做 sequence 级摘要与必要字段比较。
  - 保证发布用 `img_rgb/img_cp/new_frame_` 在原版相同位置可访问；若着色仍在 LIO 进程，则回传其只读发布上下文或明确将 parity 输出范围限制为轨迹/状态并单独记录。
- **Current evidence (2026-12-09)**: parity VIO 进程持续持有自己的 `VIOManager`、持久 `feat_map` 视觉点地图和当前/参考 Frame；每包只替换 LIO 的临时平面查询树，不删除视觉点地图。8 秒、59 个 LIO odom 的窗口内，连续 VIO/LIO 交替后的状态与 covariance 仍与原生逐位一致，说明该窗口内的视觉地图更新顺序和标量上下文已对齐。LIO client 没有本地 `new_frame_`/彩色图像，因此显式跳过 `publish_frame_world()` 与 `publish_img_rgb()`，但保留原发布函数对 `pcl_w_wait_pub` 的消费门闸；当前 parity 输出范围仅限状态、covariance、odom/trace，不包括原生彩色图、视觉点云、PCD 和完整视觉发布上下文。尚未做视觉地图对象/patch 级摘要、TD 专门长窗、全量 Retail 和输出 parity，Task 7 不能标记 completed。
- **Acceptance Criteria Addressed**: AC-4, AC-5, AC-8
- **Test Requirements**:
  - `rule` TR-7.1: 连续多个 VIO 包的视觉地图 key、点数、观测数、关键位置/法向/ref-patch 状态和确定性摘要一致，无重复创建、丢失观测或错误对象身份导致的差异。
  - `rule` TR-7.2: 从第二个 VIO 包起，所有跨帧字段满足与原版相同的前置条件；TD/exposure/frame_count 和图像时刻偏移一致。
  - `rule` TR-7.3: 发布/记录的 VIO odom 与 `new_frame_` 状态、stamp 和坐标系一致；不需要的 PCD/图像传输不得反过来改变算法状态。
- **2026-12-10 输出上下文实测**: `parity_native_output` 路径可运行且不改变 8 秒状态 trace（694/694 PASS）。有效对照为 `r2n_output_capture004` vs `r2vd_output_capture004`：58/58 `/rgb_img` 原始 payload 一致，117/117 `/cloud_registered` 数量/布局及 x/y/z 一致，但 57 条 rgb 不同、58 条 raw data SHA 不同；首个 raw-only 差异 index=1 仅 padding 不同，首个 rgb 差异 index=3。代码定位到 D 只回传 `img_cp` 并同时恢复成 `img_rgb/img_cp`，而原生点云染色使用未绘制的 `img_rgb`，`img_cp` 上有启用的 tracking 圆点绘制；该缺陷与现象吻合，但尚未直接验证它解释全部 rgb 差异。详见 `ISSUES_FOR_D_AGENT.md` D-6 和 `runs/compare_r2n004_vs_r2vd004_output_messages.json`。因此“发布路径可运行”不等于输出 parity，Task 7/8 不能据此关闭。`r2n_output_capture001/002` 是采集器 domain/PYTHONPATH 试跑，`r2n_output_capture003` 为旧 schema 记录，均不得作为最终字段证据。
- **Notes**: 不允许只比较最终位姿而忽略视觉地图；地图分叉会在后续帧放大。

## Task 8: 短窗端到端 parity 与故障注入负例

- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 7
- **Description**:
  - 选择覆盖初始化、连续 LIO/VIO、Guard 跳过、视觉建点/观测更新和至少一次 TD 候选更新的短窗；若 TD 在 Retail 上未触发，使用现有单元/合成路径单独验证，不伪造真实触发。
  - 运行原生与拆分完整 LIVO，按 Task 2 比较全部 sequence、状态、协方差、点/平面、视觉地图和输出；迭代修复首个分歧。
  - 完成 AC-7 的丢图像、改协方差和延迟 ack 三类故障注入。
  - 保存每次失败的最小复现、源码/ELF 哈希、比较器版本和修复前后证据；失败 run 不删除。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-4, AC-5, AC-7, AC-8
- **Test Requirements**:
  - `rule` TR-8.1: 短窗所有已执行 sequence 通过 AC-2 至 AC-5，不存在未解释的缺失/额外包；报告最大差值和 bit-identical 统计。
  - `rule` TR-8.2: 三类故障注入均被比较器或门闸在正确阶段检出，无一被标记 PASS。
  - `rubric` TR-8.3: 首个分歧定位质量；scale 1-5；1 = 只有最终 ATE；3 = 有包序号和日志但缺少字段/地图证据；5 = 能给出 sequence、阶段、输入、字段和首次传播路径；threshold >= 4；证据为 parity 报告。

## Task 9: Retail 全量慢放与可复现交付

- **Status**: `pending`
- **Priority**: medium
- **Depends On**: Task 8
- **Description**:
  - 冻结通过短窗的源码和 ELF，以足够慢速率/逐包门闸运行完整 Retail；如资源不足，先保留失败证据并申请分段检查点方案，不擅自重置状态。
  - 对全量输入、sync、Guard、LIO/VIO 状态、地图摘要和轨迹输出执行同一比较；记录资源、heartbeat、播放 rc、节点退出和 recorder 行数。
  - 生成机器可读 summary 与简洁复现入口；明确哪些模式已 parity、哪些外部 LIO/A/B/C 仍是适配路径。
  - 最终逐文件/hunk 审查改动，确保没有算法调参、A/B/C 行为变化、构建产物或他人文件被意外纳入。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-4, AC-5, AC-6, AC-8
- **Test Requirements**:
  - `rule` TR-9.1: 全量所有应处理 sequence 和输出一一对应并满足既定容差；若因资源阻塞，状态为 `blocked` 且有明确位置/资源证据，不能写成 PASS。
  - `rule` TR-9.2: 新 run manifest 包含完整输入/配置/ELF/源码差异、domain、速率、超时和复现命令；输出仅位于批准的 parity 目录。
  - `rule` TR-9.3: `git diff` 与文件所有权清单一致，无未声明的算法参数修改、commit/stage/revert 或他人产物删除。
- **Notes**: 全量 ATE/官方轨迹结果只能作为附加回归信息，不能覆盖任何 sequence 级失败。

## Task 10: 独立只读复核与交付结论

- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 9
- **Description**:
  - 由未参与实现的独立上下文审查实际调用链、协议、序列化、回写、比较器和原始 run 证据，而不是只阅读实现者总结。
  - 核对每个 AC 的独立证据、失败负例和残余限制；将 actionable finding 转回修复队列并增加回归。
  - 明确当前 parity 是否覆盖完整 LIVO、仅 LIO、输出记录和外部 A/B/C；未覆盖项不得笼统宣称“所有拆分均等价”。
- **Acceptance Criteria Addressed**: AC-1 至 AC-8
- **Test Requirements**:
  - `rule` TR-10.1: 每项 AC 至少有一份可重开的原始证据，所有检查点通过且无未处理 actionable finding；否则结论为 fail/blocked。
  - `rubric` TR-10.2: 对照结论可信度；scale 1-5；1 = 仅 ATE 接近；3 = 逐包状态对账但回写/地图证据不全；5 = 输入、调度、状态、协方差、地图、输出和负例均闭环且边界声明准确；threshold >= 4。
