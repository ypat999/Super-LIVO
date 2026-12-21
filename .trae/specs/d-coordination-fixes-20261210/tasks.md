# D 协调问题修复与验证 - 实施计划

## Task 1: 冻结当前基线并补齐可复现构建
- **Status**: `in_progress`（ws_coord_20261210 构建、测试与全量 ELF 已核验；最终源码冻结/交付审查待做）
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 记录主仓/子模块 HEAD、工作树 diff 和 split/FL2 ELF 哈希；使用独立 `ws_coord_20261210`，不覆盖其他任务 install。
  - 先构建当前源码并运行已有 codec、split 单元测试，区分旧清单已修项与新增回归。
- **Acceptance Criteria Addressed**: AC-1, AC-6, AC-7
- **Test Requirements**:
  - `rule` TR-1.1: 构建成功且 fast_livo 头/库与 split 使用同一源码；4 项以上现有测试及 codec 测试通过。
  - `rule` TR-1.2: baseline.json/manifest 记录 commit、diff hash、ELF SHA256 和关键源码 SHA256。
- **Notes**: 当前主仓分支 `fl2-native-parity-20261209`，FL2 HEAD `78a7fa1`，但之后存在并行未提交修复；不得回退这些改动。
- **2026-12-11 补充**: 新基线快照 `parity/coord_20261210/baseline_20261211.json` 记录主仓 HEAD `b81e2307…`、FL2 HEAD `78a7fa1…`、工作树 binary-diff SHA、当前 runner/FL2/split 源码 SHA 和三个已测 ELF。全仓 diff SHA 会随其他并行编辑变化，单次 run 的 manifest 与关键文件 SHA 才是具体证据的准确版本；`FREEZE_candidate_coord_full002.json` 继续对应全量通过版本。

## Task 2: 闭合协议负例、RPC 超时和 direct 停滞看门狗
- **Status**: `in_progress`（RPC timeout、真实协议/sequence、stall、图像接受原因均已补测；仅剩传输层重复/迟到 response 的适用语义与正常回归归档）
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 复核并补齐 state/cov/PV/voxel/RS/image_time 的副作用前校验和 sequence 状态机测试。
  - 提供可在测试中缩短的 RPC timeout；覆盖 stale/duplicate/late response、ack hold、VIO 退出。
  - 将 direct 进度看门狗移到独立于 `fed/eof` 分支的位置，记录最后完成 sequence、bag index、等待原因；超时写 BLOCKED/processing_stalled 并终止本 run。
  - 为图像 duplicate/loop_back/too_close/no_lidar_yet 增加 parity-only 结构化接受/拒绝原因。
- **Acceptance Criteria Addressed**: AC-1
- **Test Requirements**:
  - `rule` TR-2.1: NaN/Inf state/cov/PV/voxel、畸形长度、截断树、错误 schema、重复/跳号请求均在 processFrame 前拒绝。
  - `rule` TR-2.2: stale/duplicate/late response、ack timeout、VIO 提前退出均使 run 非 VALID，且无后续成功 sequence。
  - `rule` TR-2.3: 主动 stall 在超时内生成含 sequence/index 的 BLOCKED 报告；重复/回退/过近图像的 native/split 接受原因一致。
  - `rule` TR-2.4: 正常 8 秒 native/split 回归 694/694 events、state/cov 最大差 0。
- **2026-12-11 新增实测**:
  - `coord_rpc_timeout002` 使用 `ws_coord_20261210` LIO ELF `757f1fc7…`、`parity_rpc_timeout_s=1`，第 5 个 RPC 挂起后约 1 s 抛 `VIO parity RPC timeout sequence=5; parity channel is not resumable`；runner rc=2、validity INCOMPLETE、未依赖 odom watchdog，最后未闭合 trace seq18 `vio_before`。报告 `runs/coord_rpc_timeout002/tr63_ack_hold_report.json`。`coord_rpc_timeout001` 因误用旧 `ws_guard_split`（无 timeout 参数实现）而中止，不得作为证据。
  - `coord_protocol_sequence004` 用真实 schema 5 首帧 CDR（25 state/361 cov/10298 PV points/1641 voxels）验证：错误 schema、NaN covariance、空 `pv_point_i`、NaN image_time 均在 `processFrame` 前拒绝；随后合法 seq=1 成功，证明失败请求未推进 expected sequence；重复 seq=1 与跳号 seq=3 仍分别得到 expected=2 拒绝。报告 `runs/coord_protocol_sequence004/tr53_sequence_request_report.json`。短定长 CDR/畸形 voxel 的 C++ 负例仍由 `test_vio_parity_codec` 覆盖。
  - `coord_watchdog_stall001`：0.2 s stall 配置在 sequence 9、bag_index 115 写 `BLOCKED/processing_stalled`，stall JSON 含 `last_completed_sequence=9`、accepted=115，runner 非 VALID。
  - `coord_image_reject002n/d`：6 消息合成 bag（真实图像/LiDAR CDR）中，native 与 split 均依次产生 `no_lidar_yet → accepted → duplicate → too_close → loop_back`，stamp 一致；因故意无 IMU，两侧均 `BLOCKED/unprocessed_lidar_at_eof`、next_index=accepted=6，不作为 VALID/状态 parity 证据。报告 `runs/coord_image_reject002_report.json`；生成器与相机 YAML 位于 `coord_20261210/image_reject_bag`。`coord_image_reject001` 缺相机配置，不算故障行为证据。
  - 传输层重复/迟到 response：当前 LIO 对每个请求同步 `future.wait_for()`，没有并发在途请求或 response 去重表；同一 future 的重复/晚到 response 没有第二个可匹配请求。已测的 stale/future/旧 seq response 属于**错误序号 response**，不能冒充传输层重复/迟到。若 TR-2.2 坚持此类注入，需要 D 明确要测试的传输语义和可注入点；否则应把该项限定为“单在途请求下错误/重复序号与超时 fail-closed”。
  - 正常回归 `coord_regress001n/d`：两侧 VALID/COMPLETE，694/694 events、first mismatch=null，rot/pos/vel/bias/gravity/inv_expo/cov 最大差均 0，cov 501068/501068 bit-identical；58/58 视觉摘要零差异。报告 `runs/compare_coord_regress001_trace.json`、`coord_regress001_visual_digest_report.json`。

## Task 3: 分离输出图像并完成输出消息 parity
- **Status**: `completed`（任务局部 TR-3.1/3.2/3.3 已由 8 秒证据满足；全量输出比较不属于本任务 TR，另列后续覆盖）
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 扩展 response，分别携带 `img_rgb` 与 `img_cp`；LIO 分别恢复，禁止用跟踪圆点图染色。
  - 保留 camera pose/id 等发布上下文，使原生位置的图像、彩色云发布可执行；若仍有缺失，定位并补齐最小字段。
  - `d_native_parity` 默认记录 `/vio/odom_lidar:vio.tum`。
  - 增加 output capture 对比：图像 payload、点云有效 x/y/z/rgb、padding 单独分类。
- **Acceptance Criteria Addressed**: AC-2
- **Test Requirements**:
  - `rule` TR-3.1: codec/消息测试验证两张图像独立且完整；8 秒 58 张 `/rgb_img` 和对应点云逐消息比较，有效 x/y/z/rgb 无失配。
  - `rule` TR-3.2: `d_native_parity` 未显式指定 recorder 时 manifest 含 vio.tum，采集成功且与 native 最大差 0。
  - `rule` TR-3.3: 输出差异报告将 raw padding 与语义字段分开，不以 raw hash 代替颜色比较。
- **Completion Evidence (2026-12-11)**: `ProcessVioFrame.srv` schema 5 分别携带 `output_image`（tracking 发布）与 `output_color_image`（染色）；`testOutputImagesDistinct()` 验证两个字段独立，现有 codec 测试纳入 CTest。`co002n/co002d` 均 VALID，58/58 图像 raw+semantic 一致，117/117 点云 x/y/z/rgb 等语义字段零失配；58 条 raw/padding 差异单独分类，`compare_co002_outputs.json` 总语义状态 PASS、`raw_status=FAIL`。`co002d` 未显式指定 recorder，manifest 的 `recorders` 自动包含 `/vio/odom_lidar:vio.tum`，58/58 matched、最大差 0（`compare_co002_vio.json`）。全量图像/点云消息比较仍未执行，不能由本完成状态外推。

## Task 4: 视觉地图确定性摘要
- **Status**: `completed`（TR-4.1/4.2 已满足；未单独做摘要开关性能计时基准）
- **Priority**: medium
- **Depends On**: Task 3
- **Description**:
  - 在 VIO 进程增加默认关闭的 parity 视觉摘要：排序后的视觉点 key、观测数、收敛/ref-patch 状态、position/normal/patch 摘要、Frame id/stamp/T_f_w_/图像 hash、TD/exposure/frame_count/grid 摘要。
  - 将摘要并入 trace 或独立 JSONL，并支持首个分歧序列导出更完整对象。
- **Acceptance Criteria Addressed**: AC-2
- **Test Requirements**:
  - `rule` TR-4.1: 8 秒 native/split 摘要逐包一致，同输入两次 split 摘要一致；map 遍历顺序不影响哈希。
  - `rule` TR-4.2: 关闭摘要时不产生额外逐帧全量 patch 开销，正常 trace 字段保持兼容。
- **Completion Evidence (2026-12-11)**: `compare_coord_full002_visual_digests.json` 已有全量 1022/1022 一致。新增 `compare_coord_split_visual_repeats.json`：`coord_digest003d` vs `coord_preload001d` 76/76 相同；`coord_digest003d` vs `coord_digest004d` 的 58 个共同实际 VIO 包零差异，后者按最终清理不再为 18 个 no-processFrame 提前返回携带旧摘要，仅比较共同包并显式记录覆盖差。`coord_digest_off001` 显式 `visual_map_digest=false`，与 `coord_regress001d` 开启摘要的 trace 对比：两者均 4378 events，移除参考中的 `visual_map` 后所有 JSON 字段逐事件完全一致，关闭侧 0 个摘要字段，报告 `runs/compare_coord_digest_on_vs_off.json`。源码 `vio.cpp` 的关闭分支只检查 bool、清空字符串/frame，不遍历 map、不计算图像/patch SHA；未进行单独 wall-clock 性能基准，因此结论限于“无摘要遍历/哈希工作 + trace 兼容”，不是量化提速。

## Task 5: 有界水位 direct replay
- **Status**: `blocked`（现有 streaming 不预载全 bag；简单按总队列高水位停读存在同步饥饿，需明确分 topic 额度/依赖调度后再实现。Unblock Condition: 确认每类队列上界与“队首阻塞时仍可读取后续必需 topic”的调度规则，或提供等价有界输入设计）
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 将全量预载改为可配置高/低水位，按已处理 bag index 释放消息；保留原始顺序、内容哈希、EOF 排空和背压。
  - 记录队列深度、已释放 index、RSS/峰值；保留有限窗口 preload-all 用于对照。
- **Acceptance Criteria Addressed**: AC-3
- **Test Requirements**:
  - `rule` TR-5.1: 超过水位的短/中窗回放输入数、哈希和 trace 与 preload-all 完全一致，峰值内存不随全 bag 消息数线性增长。
  - `rule` TR-5.2: 全量 Retail 在有界水位下完成或因明确资源/处理原因 BLOCKED；不得 OOM 后仍记 VALID，不得丢帧。
- **2026-12-11 设计核查**: `parityDirectPump()` 在非 preload-all 模式下每次只读取/反序列化一条原始消息并立即释放 `pending`，全量 `coord_full002` 使用的就是该路径，因此“streaming 仍把全 bag 原始 CDR 留在内存”并不成立；但解码后的 IMU/LiDAR/图像队列没有显式上界，`--direct-preload-all` 仍会预载全窗，且没有 released-index/水位统计。曾尝试加入 per-topic 水位字段，审查到“LiDAR 队首满时停止读取会阻断后续 IMU/图像，导致 sync 永远无法满足”后已全部撤回；当前 `LIVMapper.cpp`/`.h` 与冻结候选哈希一致，没有留下半成品。下一步必须明确分 topic 额度和越过阻塞队首读取必需消息的规则，不能通过跳包实现。TR-5.1/5.2 未关闭；已有全量 RSS（native/split 约 674664/331396 KiB）只作资源观测，不是有界水位证明。

## Task 6: B 方案 PCD、诊断审计和覆盖率门槛
- **Status**: `in_progress`（两次真实短 run PCD、26 项 Python 审计/gate 测试和 Huber 数值/参数测试已通过；真实端到端 PCD_MISSING/TIMEOUT 注入仍待补）
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 增加 `pcd_max_points`、`pcd_save_interval_frames`、`pcd_save_uncolored` 显式 launch 参数并传入 common_visual。
  - 等待 SIGINT 后保存完成/文件稳定，解析 PCD 头并写入 manifest；缺失/超时添加 PCD_MISSING/PCD_SAVE_TIMEOUT。
  - 收集 residual/factor debug/factor trace 的路径、行数、SHA256，计算 accepted/residual/coverage/median 与 huber source；增加默认关闭的 `--min-coverage`。
  - 增加 `b_huber_delta_px`，默认不改变现有行为；三个 huber 相关值写入 manifest。
- **Acceptance Criteria Addressed**: AC-4, AC-7
- **Test Requirements**:
  - `rule` TR-6.1: 两次 35 秒以内短 B run 均生成可解析 `x y z rgb` PCD，manifest 含头、点数、大小、SHA256、mtime 和退出/保存证据。
  - `rule` TR-6.2: 缺失 PCD 和模拟保存超时分别正确标记；有效 PCD 不被误判。
  - `rule` TR-6.3: 独立脚本重算 coverage/median 与 manifest 一致；低覆盖门槛产生 LOW_COVERAGE，默认关闭不改变 validity。
  - `rule` TR-6.4: huber 默认参数和数值路径不变；显式 delta 生效且 manifest 可追溯。
- **2026-12-11 增量证据**: Python `test_task6_task7_profile.py` 当前 **26/26 PASS**，结果写回 `test_task6_task7_profile.results.json`。其中 PCD 测试覆盖旧文件排除、缺失、bounded wait、不完整文件 timeout、有效/空 PCD 和 ASCII header；新增 `test_final_validity_gate_missing_timeout_and_valid` 直接验证最终 reasons 的 `PCD_MISSING`、`PCD_SAVE_TIMEOUT`、有效不追加及 disabled 不生效。为使该分支可测，将 `fl2_experiment.py` 的原有 PCD gate 等价提取为 `apply_pcd_validity_gate()`，没有改变判定顺序或默认行为。TR-6.2 的**真实端到端缺失/保存超时 run** 仍未执行，不能仅凭函数测试标为完整端到端 PASS。
- Huber：`ctest -R test_split_types` 与 `ctest -R test_vio_parity_codec` 均 PASS；前者包含 `huber_delta_px=1→2` 时大残差 Huber median 增大的数值断言。`check_huber_dry_run.sh` 生成 `dry_huber_delta25.json`、`dry_huber_override40.json` 和 `huber_dry_run_report.json`：CLI 2.5 写入 manifest，最后一个 `--launch-arg b_huber_delta_px:=4.0` 正确覆盖为 4.0。该 dry-run 只证明参数优先级/追溯；数值生效由 C++ 测试证明，未另跑非默认 delta 的完整 B 回放。

## Task 7: 序列 profile 与 A 侧诊断契约
- **Status**: `in_progress`（真实 reprojection 列已核验；pose6d 真实样本和跨序列启动待验）
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 实现 `--profile`/`--sequence`，校验 bag、offset、camera、visual B 和 FL2 参数；禁止跨序列静默沿用 Retail 外参，manifest 记录 profile 哈希。
  - 确认并补齐 `acc_available`、pose6d raw H/b/obs_in 空值语义、`recv_wall_ns`、权重来源、H host eig/info cap 等追加列；保留旧列顺序。
  - 未填充 `plane_residual_var` 写 -1，真实值保留非负；补充协方差推导/PSD 示例和 IMU 后验纪元的最小只读元数据或可靠文档规则。
  - 增加 image relay launch 冒烟、本地 Log/result 目录处理和 SIGINT 关闭修复。
- **Acceptance Criteria Addressed**: AC-5, AC-7
- **Test Requirements**:
  - `rule` TR-7.1: 缺失任一 profile 必需项 fail-fast；合法 Bright_Screen_Wall 短窗可启动且参数来源可追溯。
  - `rule` TR-7.2: pose6d/reprojection 合成或真实样本的 CSV 断言通过；旧 74 列名称和顺序保持兼容，新列只追加。
  - `rule` TR-7.3: 未填充 plane residual 为负；协方差说明和一帧特征值样例可复核。
  - `rule` TR-7.4: 两次 SIGINT 无 wait-set abort/SEGV；relay 冒烟通过，`open fail` 不再被误认为图像断流。

## Task 8: VIO 图像足迹最终修复与长窗回归
- **Status**: `in_progress`（守卫始终生效，34 秒及默认 MP=4 全量 native/split 通过；最终策略/ASan 待定）
- **Priority**: high
- **Depends On**: Task 3, Task 6
- **Description**:
  - 审查现有默认 OFF 的 `FL2_PARITY_GUARD_VIO_IMAGE_FOOTPRINT`，将其整理为明确的最终边界策略；保持正常点权重、噪声和 Guard 不变。
  - 检查 `updateStateInverse()`/`getImagePatch()` 是否有同类路径，增加非法点计数和可选首个样本诊断。
  - 重建 native/split，跑 seq584 附近、25/34 秒和可行的全量回归；记录 MP=1/MP=4 与 ASan/guard 差异。
- **Acceptance Criteria Addressed**: AC-6
- **Test Requirements**:
  - `rule` TR-8.1: 合成边界点测试覆盖 level+search_level 最大 tap；非法点被跳过且计数，合法点结果不变。
  - `rule` TR-8.2: 同 ELF native-native 两次越过 seq584 逐位一致；native-split 25/34 秒 trace 全配对，全量结果单独记录。
  - `rule` TR-8.3: 最终构建开关、默认值、ELF 和已知未覆盖项写入交接，不把实验守卫称为无条件全量 PASS。

## Task 9: 独立复核与交接
- **Status**: `pending`
- **Priority**: medium
- **Depends On**: Task 2, Task 3, Task 4, Task 5, Task 6, Task 7, Task 8
- **Description**:
  - 由新的只读 reviewer 对照三份输入清单、spec 和实际证据复核；将发现的问题物化为修复项。
  - 更新原 `ISSUES_FOR_D_AGENT.md` 和 handoff 的状态，明确已关闭/未覆盖/待用户决定项；不自行 commit/push。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-3, AC-4, AC-5, AC-6, AC-7
- **Test Requirements**:
  - `rule` TR-9.1: 每个 AC 都有独立证据或明确 blocked；无“VALID 即精度通过”的表述。
  - `rubric` TR-9.2: 交接清晰度；scale 1-5；anchors 1=无法复现，3=需口头补充，5=命令/ELF/结果/限制完整；threshold >=4。

## 2026-12-10 续作证据（coord schema5 / 硬窗口）

- 构建：`parity/ws_coord_20261210` 重新构建成功，FL2 native arch 与 split native flags 均 OFF；CTest 5/5，runner/profile 测试当前 23/23，trace 比较器 9/9。
- 协议/摘要：`ProcessVioFrame.srv` 升至 schema 5，请求增加诊断用 `img_time_offset`，response 回传 `visual_map_digest`。该偏移只进入摘要，不参与 VIO 时间更新。`coord_digest003`：native/split 均 VALID，694/694 events，76/76 `vio_after.visual_map` 全字段一致，post 59/59、vio 58/58 最大差 0。
- 输出：`co002n`/`co002d` 均 VALID，58/58 `/rgb_img` raw+semantic 一致，117/117 `/cloud_registered` 的 x/y/z/rgb 等语义字段一致；694/694 trace，post/vio TUM 最大差 0。报告 `parity/runs/compare_co002_outputs.json`。点云 raw record 仍有 58 条 padding/非语义序列化差异，`raw_status=FAIL` 不得误读为颜色或坐标失配。
- direct 调度：`coord_preload001d` preload-all 与 `coord_digest003d` 非预载流式比较，694/694 trace、post 59/59、vio 58/58 全 PASS，1802/1802、COMPLETE；LIO-only `coord_lio001n/d` 536/536、pre max `5.995204332975845e-15`、post 0。以上不是高/低水位实现或全量 RSS 证明。
- 34 秒 MP=4：`coord_vio34_001n/d` 的原始 trace 2959/2959、post 252/252、vio 251/251 全 PASS，含视觉摘要；两侧 direct 均 7571/7571、remaining_lidar=0。**split 收尾因 runner 新增 coverage 字段缺少顶层键抛 `KeyError: huber_source_counts`，未生成 validity.json**；该 runner 缺陷已修并加测试，但这次不能写成 split `VALID`，只能引用已落盘的算法/trace/TUM 证据。
- B PCD：`coord_b_pcd002` 实际播放了完整 135 秒（当时 `--window 8` 未约束 rosbag2），2,000,000 点 PCD 有效，但不得作为 8 秒证据。`coord_b_pcd004` 使用新硬窗口，实际 1802 条/ordered CDR `0764911e…`，生成 661,227 点完整 XYZRGB PCD（10,579,816 bytes），coverage 34/34、CLEAN_EXIT、无 SEGV；short partial-window 的 `DEGRADED/PARTIAL_WINDOW_NOT_FOR_ACCURACY_TABLE` 是既有精度表限制。
- runner 窗口：Humble `ros2 bag play` 无 playback-duration。新增单 `.db3`、三 topic 的 SQLite 只读复制窗口，保留消息/topic ID、时间戳和 CDR，并用原 metadata 的类型/QoS 别名。真实 Retail 8 秒切片与 direct 清单均为 1802 条、同一 ordered-CDR 哈希。`coord_b_pcd003` 因初版误用 DB 中旧雷达类型 `livox_ros_driver/msg/CustomMsg` 被播放器忽略，已终止并保留为失败配置；`coord_b_pcd004` 改用原 metadata 的 `livox_ros_driver2/msg/CustomMsg` 后正常。多 db3、空窗口和边界条件仍需补强/明确限制。
- Huber 审计：CSV 实际 `huber_source` 优先于 launch 推断。`coord_b_pcd004` 的 34 行均为 `legacy_quality_x_obs`，而旧汇总写 `host_recomputed`；已新增 `huber_source_counts` 与 `configured_huber_source`，并保存 `coord_b_pcd004_posthoc_audit.json`。不修改原 CSV，也不把这次事后重算冒充原 manifest 已更新。
- 只读复核：窗口/摘要改动无 P0/P1；已修 `end==last` 半开区间边界、非零 start 的 origin 口径和空点云提前返回携带旧摘要。新增边界测试后 Python 24/24。`--start>0 --window=0`（从偏移到 EOF）当时仍要求 `window_s>0`，全量后已修复为 `end=None` 时仅设下界并补测试；`start=0/window=0` 全量路径不受影响。多 db3 仍显式不支持。
- 全量过程：`coord_full001` 因运行中修改 runner 边界而在 native 早期主动中止，不能作为全量证据，进程已按已知 PGID/PID 清理。冻结候选 ELF 哈希见 `parity/coord_20261210/FREEZE_candidate_coord_full002.json`；`coord_digest004` 在最终摘要清理后再次 694/694 PASS。有效全量为 `coord_full002`。
- **默认 MP=4 全量已通过（`coord_full002`）**：native/split 均 `VALID/reasons=[]/CLEAN_EXIT`，各 30157/30157 输入、2707 sequence、remaining_lidar=0，独立 input verify PASS；11850/11850 events、全状态及 8,555,700 个 covariance 元素 bit-identical（ratio=1.0），post 1023/1023、vio 1022/1022 最大差 0，1022/1022 个视觉摘要一致。报告：`parity/runs/compare_coord_full002_trace.json`、`compare_coord_full002_visual_digests.json`、`pair_summary_coord_full002.json`。这是**非预载单 pending 流式 direct + 视觉摘要 + 始终生效足迹守卫**的默认 MP=4 全量结果；不是有界高/低水位、preload-all 全量或全量输出消息 parity。native/split peak RSS 分别约 674664/331396 KiB。
- 非零 start 到 EOF 的物化缺口已修复并新增测试；Python 当前 25/25。多 db3 仍显式不支持。
- 未完成：有界水位/释放 index、完整故障矩阵、真实 pose6d 样本、跨序列 profile 启动、显式 `b_huber_delta_px` 实跑、ASan/最终足迹策略、全量图像/点云消息比较和最终独立复核仍未闭环。
