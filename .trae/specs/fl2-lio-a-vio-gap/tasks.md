# FL2 LIO + A 与 FL2 VIO 差距分析 - 实施计划

## Task 1: 固定当前版本、构建与同窗口实验协议
- **Status**: `completed`
- **Completion Evidence**:
  - 当前 `/tmp/unified_abcd_ws` 的 `fl2_lio_node`（2026-12-07 23:14）和 A exporter（22:07）新于对应源码；共享 `D/ws/install` 过期，未使用或覆盖。source SHA256 写入输出目录 `source_sha256.txt`。
  - `test_color_accuracy` 14/14 PASS；独立 domain 214–217、CPU 8–10、独立输出目录和 QoS 已执行。其他 agent 的 FL2/构建进程未清理。
  - 首轮 1.0x/3 s 为脚本变量事故，V0b 仅 32 条 TUM；V0c 1.0x 积压严重；改用 0.5x。另修复 `SECONDS` 保留变量导致的 3 s 超时，改为 `PLAY_SECONDS`。V0d 因 VIO processed=9/gap=77 标 degraded，不作有效 VIO 画质基线。
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 核对当前 D/A/FL2 源码 hash、overlay 可执行文件时间和 `factor_time_mode=image` 实现；在独立输出构建目录重建过期目标并运行相关 C++/Python 测试。
  - 复用并最小适配 `run_capture_group.sh`、record/eval 工具到本轮输出根目录；启动前记录 CPU、现存 FL2 进程、ROS domain 和 bag 信息。
  - 固定首轮 Retail bag 20–50 s、rate 1.0、图像 offset 0.1、相同标定/QoS；VIO 与 A 均保存 pre/post、逐帧 LioFrame 和因子诊断。
- **Acceptance Criteria Addressed**: AC-1, AC-6
- **Test Requirements**:
  - `rule` TR-1.1: 源码/构建/参数/命令有日志；若使用旧 `/tmp/unified_abcd_ws`，必须证明其包含当前 image-time 代码，否则使用新的独立 overlay。
  - `rule` TR-1.2: 输出目录原子新建，domain 唯一且 ≤232；不操作其他 agent 的 PID；每组 manifest 包含 start/rate/window/CPUS/play_rc。
  - `rule` TR-1.3: `test_visual_adapters`、相关 `fast_livo_split` 测试和 `test_color_accuracy` 有最终退出码；未运行项明确列出。
- **Notes**: 不修改 A/FL2/Super-LIO 算法；若发现当前构建阻断，先报告并选择独立 overlay，不覆盖共享安装。

## Task 2: 运行 FL2 VIO 与 A 当前路径基线并采集完整证据
- **Status**: `completed`
- **Completion Evidence**:
  - A0/A1/A2/A3 均有 pre/post TUM、`lio_points/frames.jsonl`、A stats、factor debug/trace；最终 published=0/0/134/161。
  - V0b–V0e 与 V1 保存 pre/post/vio 轨迹、LioFrame 和 VIO 计数。V0e processed=32/gap=141；V1 processed=12/gap=41。VIO 覆盖不足，明确标 degraded，不称为健康原生 VIO 基线。
  - 所有组 FL2 均报告 SIGINT -11；launch_rc=0 未掩盖节点死亡。
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 串行运行 `V0`：FL2 LIO + D proxy FL2 VIO；保存 pre/post/vio 轨迹、LioFrame、VIO processed/no_pose/gap 和节点状态。
  - 串行运行 `A0`：FL2 LIO + A，优先使用当前推荐 image-time 因子路径和可工作的 A 视觉配置；若默认曝光位姿仍无因子，保留失败基线，再只改 `use_exposure_pose=false` 形成 `A1-latestpose`。
  - 两组均保存 `factor_trace.csv`、`factor_information_debug.csv`、A stats、逐帧点和必要的 PCD；记录 SIGINT/退出异常。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-6
- **Test Requirements**:
  - `rule` TR-2.1: 至少一组 VIO 与一组 A 有可解析轨迹和 `frames.jsonl`；缺失/空文件标 blocked，不用日志估计替代。
  - `rule` TR-2.2: A 组记录 published、accepted、constraints、FL2 recv/applied/rejected/stale/future/dup 和 image lookup；VIO 组记录 processed/no_pose/gap/out_of_range。
  - `rule` TR-2.3: 每组有节点退出状态；launch_rc=0 不得掩盖节点死亡，FL2 已知 -11 单独列出。

## Task 3: 建立机制漏斗并定位首要瓶颈
- **Status**: `completed`
- **Completion Evidence**:
  - A0：曝光位姿不可用，0 约束；A1：最新位姿后 21,121 约束但 accepted=0；A2：assist=0 后 134 published，debug 60 行中 47 accepted/13 image_pose_lookup fail；A3：info×100 后 161 published，debug 114 行约 113 accepted/1 lookup fail。
  - A2 applied dp/dr 中位 0.253 mm/0.00135°；A3 为 3.01 mm/0.0208°。V1 同刻 VIO-LIO dp/dr 中位 4.53 cm/0.128°，但仅 13 个样本且含漂移，不作精度真值。
  - 首要瓶颈排序：稀疏 LIO/图像时基与诊断缺口 → A assist/质量门控 → 6D delta 先验收缩与 lookup → 观测模型结构差异。A1 的其他前置质量门控逐帧占比因精简 exporter 未加载 debug.visual 而未量化，标 not_available。
  - 证据：`summary.json`、`results.md` 和各 run 原始 CSV/日志。
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 解析 A 周期 stats、视觉拒绝日志、factor trace/debug 和轨迹，形成逐组 funnel：图像→跟踪→深度/约束→接受→发布→到达→图像时刻 lookup→信息更新→实际 dx。
  - 对 FL2 VIO 解析其 processed/no_pose/no_points/gap、视觉点/地图和轨迹变化，比较两种观测与更新路径，而非只比较最终轨迹长度。
  - 将首要瓶颈归入：时基/位姿支持、KLT 特征、深度/世界云、视觉门控、因子时效/图像时刻 lookup、6D 信息权重/状态修正量、结构模型差异。
- **Acceptance Criteria Addressed**: AC-2, AC-5
- **Test Requirements**:
  - `rule` TR-3.1: 每个漏斗字段有来源和统计口径；无法从现有日志恢复的拒绝分类标 null，不把“未打印”当 0。
  - `rubric` TR-3.2: 根因定位具体性；scale 1–5；1=泛称 A 效果差，3=能指出某阶段数量异常，5=有逐帧/逐因子证据区分前端、深度、时基、宿主更新和结构差异；threshold >=4。
  - `rule` TR-3.3: 只为排名第一且可由单变量实验检验的瓶颈选择后续参数，并写明预期变化与停止条件。

## Task 4: 最多三个单变量参数消融
- **Status**: `completed`
- **Completion Evidence**:
  - A1 相对 A0 仅改 `visual.use_exposure_pose=false`；A2 相对 A1 仅改 `gate.assist_degeneracy=0`；A3 相对 A2 仅改 `split.factor_info_scale=100`。V1 是 VIO 基线覆盖补救，不计入 A 的三个后续消融；相对 V0e 仅改 `split.max_pose_gap_s=1.5`，并使用不同 domain 与 bag 超时（两者速率均为 0.25×）。
  - A2 达到“产生真实因子”的预期；A3 达到“放大修正”的预期但 LOV 轻微变差，停止继续加权；V1 未形成足够 VIO 覆盖，不再扩大 gap 扫描。
  - 未运行 KLT/深度/RMSE/cond 扫描：现有证据首要瓶颈不是单一阈值，且并发导致输入稀疏，继续多变量扫描无依据。
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 候选 A（时基）：比较 `use_exposure_pose`、`pose_history_max_gap_s` 或 `split.max_pose_gap_s` 中当前失败的一项；不得同时改其他门限。
  - 候选 B（前端/深度）：仅当跟踪或深度关联是首要瓶颈时，调整有物理依据的 KLT 特征数/最小轨迹长度、深度搜索半径或世界云输入之一；不批量放宽 reproj/RMSE/cond。
  - 候选 C（宿主更新）：仅当 A 已有足够有效约束而 FL2 lookup/applied/dx 异常时，调整 `factor_time_mode`、`max_factor_age_s` 或 `factor_info_scale` 之一；权重扫描最多两个值并保留安全限幅。
  - 每组运行同窗口，保存完整配置 diff；达到停止条件即不继续扫描。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-6
- **Test Requirements**:
  - `rule` TR-4.1: 每组相对指定父基线只有一个主要参数变化，其他参数 hash 一致；配置 diff 可机器比较。
  - `rule` TR-4.2: 记录目标阶段是否改善以及副作用：发散、轨迹跳变、覆盖率、帧率、stale/future、拒绝和退出状态。
  - `rule` TR-4.3: 最多 3 个后续组；无依据或前一组 blocked 时取消剩余扫描，并记录 cancellation reason（任务内取消实验项，不需用户批准；任务状态不标 cancelled）。

## Task 5: 同 scan 配对轨迹/颜色评价与覆盖守门
- **Status**: `completed`
- **Completion Evidence**:
  - A2：55 scans/297,092 共同观测，UV 中位 0.00250 px，LOV delta +0.000480，CI [-0.000737,+0.001686]。
  - A3：128 scans/718,268 共同观测，UV 中位 0.03640 px，LOV delta +0.02381，CI [+0.01089,+0.03740]；26 个共同 scan 的 A3-A2 LOV 差平均 +0.04405。
  - V1：15 scans/32,136 共同观测的 LIO/VIO 同键比较，UV 中位 11.51 px，LOV VIO-LIO +7.660，CI [+4.573,+11.057]，1/15 scans 改善。只代表稀疏 V1 已处理帧，不代表原生 VIO 或完整窗口。
  - TR-5.3 自评 4/5：精确键、共同样本、逐 scan/块 bootstrap、覆盖与限制完整；扣分点是 VIO 样本少、无健康全窗基线、无真值。
- **Priority**: high
- **Depends On**: Task 2；参数组产生后补充其结果
- **Description**:
  - 使用 `color_accuracy_scan_multiview.py`/`color_accuracy_scan_pairs.py` 和相同相机/T_il，对 A 与 VIO 的同一批本地点、图像和轨迹做配对；固定点选择和位姿支持。
  - 分别计算 A pre/post、VIO LIO/VIO 或 pre/post 的共同键 LOV/RGB、逐 scan delta、5-scan block CI 和覆盖；不同世界系不直接比绝对颜色均值。
  - 对最终 PCD 只做点数、RGB、有限坐标和必要的补充投影；若没有逐帧共同键，明确降级。
- **Acceptance Criteria Addressed**: AC-4, AC-5
- **Test Requirements**:
  - `rule` TR-5.1: 精确键为 `(sequence, local_point_index, image_index)`；共同观测数、scan 数、图像数、覆盖和拒绝计数完整，缺失样本不记 0。
  - `rule` TR-5.2: 轨迹评价使用正确 T_wi/T_wl 与每帧 `extrinsic_il`，图像 offset 和 raw/undistorted 模型一致；合成测试通过。
  - `rubric` TR-5.3: 比较可信度；scale 1–5；1=不同 PCD 均值排名，3=有共同观测但无块 CI/覆盖，5=同点同图、位姿支持一致、逐 scan 与块 CI、覆盖和限制齐全；threshold >=4，数据不足则如实降级。

## Task 6: 形成改进路线、回归与独立复核
- **Status**: `completed`
- **Completion Evidence**:
  - 输出 `/home/ywj/slam_data/output/fl2_lio_a_vio_gap_20261208/results.md` 与 `summary.json`，将改进分为时基/诊断、A 重投影因子、深度/地图稳定性三层；未把 info×100 建议为默认。
  - Python 14/14、VFA 1/1、split types/depth checks PASS；未在并发修改后重构建，运行时二进制与最终 source hash 的差异已明确。
  - 独立 Review R1 对本轮实验/分析范围 `pass`，无 actionable finding；评分 4/5。P0/P1 代码改进仅作为下一阶段建议，未声称已实现。
- **Priority**: medium
- **Depends On**: Task 4, Task 5
- **Description**:
  - 在输出目录写 `results.md`/`summary.json`（用户本轮要求分析，允许新建结果文档），给出 VIO 与 A 的机制对照、参数实验矩阵、配对指标、根因排序和最小改进建议。
  - 将建议分为立即可复核参数、D 时基/因子语义、A 深度/地图/观测模型、FL2 VIO 等价性；每项明确证据、预期收益、风险和验证指标。
  - 核对本轮文件与 `git status`，保存 source hash、测试和进程清理结果；由全新只读审查者复核数字、坐标、结论边界和未验证项。
- **Acceptance Criteria Addressed**: AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-6.1: 汇总数字与 JSON/CSV 对账，所有历史/本轮、proxy/native、paired/unpaired 标签清楚；不把无真值路径长度当 ATE。
  - `rule` TR-6.2: 无未授权算法修改、无旧结果覆盖、无残留本轮进程；独立 Review 的 actionable findings 均修复或明确 blocked。
  - `rubric` TR-6.3: 改进路线可执行性；scale 1–5；1=泛泛调参，3=有明确环节和下一步，5=每项建议对应已证实瓶颈、最小实验、停止条件和回归风险；threshold >=4。

## Task 7: 固定阶段二版本并建立隔离构建
- **Status**: `completed`
- **Completion Evidence**:
  - 新输出 `/home/ywj/slam_data/output/fl2_lio_a_reprojection_20261208/`；目标文件初始 SHA256、Git status 和 2241 行既有目标 diff 已保存到 `source/`，未回滚或暂存他人改动。
  - `/tmp/fl2_a_reproj_ws` 使用独立 build/install，链接当前 `fast_livo_split_msgs`、`fast_livo_split`、`visual_factor_adapters`；以 `-j3` 构建，3 包全部 finished，日志 `logs/build_baseline.log`。未覆盖 `/tmp/unified_abcd_ws` 或共享 `D/ws/install`。
  - 基线 `test_visual_adapters` 1/1 通过（`logs/test_vfa_baseline.log`）；其他 B/FL2 进程未清理。
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 保存将修改文件初始 SHA256、当前 `git status`、相关进程和 CPU/内存；创建新输出目录及 `/tmp/fl2_a_reproj_ws` 独立构建配置。
  - 先构建当前相关 A/VFA 测试依赖，记录 baseline；只构建受影响包，不覆盖 `/tmp/unified_abcd_ws`、`solution_d_fastlivo2/ws/install` 或其他 agent 的安装。
- **Acceptance Criteria Addressed**: AC-11
- **Test Requirements**:
  - `rule` TR-7.1: manifest 含 source hash、overlay、依赖来源、构建退出码和二进制时间；若无法隔离构建，状态转 blocked 并记录原因。
  - `rule` TR-7.2: 不 kill 非本轮进程，不修改无关工作树文件；新输出目录不存在或为空。

## Task 8: 修复历史位姿/诊断接线并导出逐帧漏斗
- **Status**: `completed`
- **Completion Evidence**:
  - 2026-12-09 在当前工作树重建 VFA：`/tmp/fl2_a_current_vfa_ws`，链接 D generic parity 依赖；`test_visual_adapters` 与 `test_snapshot_retry` 2/2 PASS。A `test_factor_snapshot`、`test_color_pose_lookup` 2/2 PASS；D `test_split_types/test_depth_service/test_rgb_map_accumulator/test_vio_match` 4/4 PASS。
  - `a_export.pose_history_max_gap_s=1.5`、`wait_future_pose_s=0.25`、`debug=1/1` 在 R01 启动日志确认；普通与 body-color 加载路径均有代码读取。注意 A YAML/ROS 参数必须使用扁平点号键：`visual.max_future_pose_s`、`gate.assist_degeneracy`、`debug.enable`，嵌套 `visual:` 映射不会覆盖。
  - R01/R02 的 `a_frame_diagnostics.csv` 均为 32 列；覆盖 pose missing、future/interpolation gap、质量/分布拒绝、accepted 和 published。未统计字段为空。
  - 时基等待已保留并验证：R01 `future_gap=0.020` 实际生效，R02 33 个发布帧、R01 37 个发布帧。
  - TR-8.3 证据：诊断计数位于 `reproj_->build()` 与 `decision` 完成之后（`visual_pipeline.cpp:2035-2174`），只读取 `reproj_stats/depth/decision`，未参与 build、门控或权重计算；回调在 exporter 中仅做序列化/发布。`test_factor_snapshot` 对投影与快照字段通过。故本轮按“只读旁路”关闭该项，不宣称做了修改前后逐位 CSV 对照。
- **Priority**: high
- **Depends On**: Task 7
- **Description**:
  - 修改 `a_pipeline_factor_exporter.cpp`，在普通与 body-color 分支统一读取 `a_export.pose_history_max_gap_s`，加载 `debug.enable/debug.visual`，并打印 effective factor mode/gap/debug。
  - 在 A `FactorSnapshot` 中增加可选诊断字段（不改变消息 schema），覆盖 pose、前端、深度来源、blocks、gate 和 update；在 pipeline 的 pose-missing 提前返回路径也发出最小快照。exporter 写 `a_frame_diagnostics.csv`，字段缺失留空。
  - 保持 A 原有日志、更新决策和默认数值不变；新增字段只在回调/诊断路径计算，不改变残差、门控或权重。
- **Acceptance Criteria Addressed**: AC-7, AC-10
- **Test Requirements**:
  - `rule` TR-8.1: 配置测试/短运行证明普通路径的非默认 gap 与 debug 开关生效，body-color 路径不回退。
  - `rule` TR-8.2: 合成或真实测试覆盖 pose-missing、too-few/quality reject、tracking-only、accepted 四类记录；CSV 可解析，未统计字段为空而非伪造 0。
  - `rule` TR-8.3: 比较修改前后同一输入的 blocks/decision/weights，证明诊断接线本身不改变算法结果（或差异有明确来源）。

## Task 9: 实现并测试可选 A 世界点重投影发布
- **Status**: `completed`
- **Completion Evidence**:
  - `a_export.factor_mode=pose6d|reprojection` 已实现，默认 `pose6d`；reprojection 使用 `fromA()` 保留 feature id、`p_world`、原始 `uv`、variance/weight/valid、实际 K 和曝光 stamp，source=`a-world-points`。R01/R02 实际消息经 FL2 接收并完成投影。
  - `test_visual_adapters` 当前源码重建通过，覆盖非单位外参、无效快照、source/stamp/weight/variance 等；既有 B/C 转换测试未回归。
  - 默认 6D 由 R03 实跑验证：exporter 日志 published=40，FL2 accepted=35；未同时发布 reprojection。
  - 遗留边界：factor sequence 是发布序号，跨日志必须按 `factor_stamp==exposure_stamp` 对齐 A snapshot；不能用 sequence。
  - **Review R2 action 已修复（2026-12-09，用户确认 A 专用 exporter 可直接改）**：新增 `factorFromA()`，显式接收 `lio_sequence/host_pose_time/factor_sequence`；reprojection 消息使用 `latest_frame_sequence_`，不再使用 `snapshot.sequence`。dump 前 68 列布局保持兼容，第 5 列写 LIO sequence，A 快照序号追加为第 69 列 `a_snapshot_sequence`。`test_visual_adapters` 以 A seq=9、LIO seq=41、publication seq=77 断言三者不混用，VFA 2/2 PASS。新 exporter SHA256 `f24fc78f…d0ab58`。R09 在线短窗因 LIO 稀疏 0 因子，未把它作为在线字段证据；字段验收由纯函数映射测试提供。
- **Priority**: high
- **Depends On**: Task 7
- **Description**:
  - 在 exporter 增加 `a_export.factor_mode=pose6d|reprojection`，默认 `pose6d`；`reprojection` 使用 `fromWorldObservations()`，source 为 `a-world-points`，保留 feature id、p_world、uv、variance、weight、valid 和实际 K。
  - 使用 snapshot 的真实曝光 stamp、`T_wl_raw`（或经测试确认的基准）与 `T_lc`；明确 anchor/host stamp 填法，不启用 B 专用 anchor-age inflation。sequence 在两种模式共用单调空间，避免接收端去重冲突。
  - 增加 A snapshot→WorldObservation 的转换测试和 VFA 字段测试；必要时增加不依赖 ROS 的纯函数，避免仅靠在线消息验证。
- **Acceptance Criteria Addressed**: AC-8, AC-11
- **Test Requirements**:
  - `rule` TR-9.1: 非单位 T_wl/T_lc/K、不同 id、无效/NaN 观测、空 obs 和 min_obs 均有断言；source/stamp/sequence/weight/variance 与 snapshot 一致。
  - `rule` TR-9.2: 默认配置只产生原 6D source/kind；显式 reprojection 不产生 6D，且 `only_source=a-world-points` 能被 launch/脚本正确选择。
  - `rule` TR-9.3: `test_factor_snapshot`、`test_visual_adapters` 通过，既有 C/B 转换测试不回归。

## Task 10: 串行 dry-run、注入和同观测配对复测
- **Status**: `completed`
- **Completion Evidence（2026-12-09）**:
  - 新输出根：`/home/ywj/slam_data/output/fl2_a_stage2_current_20261209/`。R01 evaluate-only 28/28 成功，同点径向残差中位 `2.38994→2.38501 px`，28/28 下降；R02 reprojection 真实注入 24/24 accepted，`2.26713→2.25850 px`，24/24 下降，applied dp/dr 中位 `0.0456 mm / 2.31e-5 rad`，最大 dp `0.120 mm`。
  - R03 同窗口 6D：35/35 accepted，applied dp/dr 中位 `0.4389 mm / 5.22e-5 rad`，最大 dp `1.618 mm`。R03 虽配置 `use_source_image_pose=true`，6D 不进入 A-world 专用分支，实际仍为 host `pose_source=1`；R02 重投影为 source4。因此严格同 host 的 6D/reproj 对照引用 R05/R06，不把 R02/R03 称为位姿来源也相同的单变量对照。实际 scan 覆盖和后续状态已分叉，不能做跨组绝对 LOV/轨迹排名。
  - 同 run 精确键 `(sequence, local_point_index, image_index)` 颜色评价：R02 1,208,530 共同观测/87 图/314,202 点/41 scans，LOV post-pre `-0.0001473`，5-scan block CI95 `[-0.0003752,+0.0002032]`，16 改善/19 恶化/6 不变；R03 1,261,541 观测/89 图/337,384 点/44 scans，`+0.0029714`，CI95 `[-0.0000062,+0.0053487]`，12/26/6。两组均无统计可辨的颜色收益。
  - TR-10.3 自评 **4/5**：已补齐真实 dry-run、正常 host 图像时刻位姿、源端/宿主残差、applied、2 s 与 0.20 s 两组时效条件、6D 同窗口对照、精确键配对、逐 scan 与块 CI。扣分/限制：0.20 s 下 accepted 很少，跨 mode 注入后覆盖和状态分叉，因此结论只覆盖当前短窗与 degraded 条件，不能证明实时或全量收益。
  - **host 位姿补测（2026-12-09）**：R04 `use_source_image_pose=false` evaluate-only 29/30 成功（1 个 `image_pose_lookup_5`），`pose_source=1`，残差中位约 1.16 px、29/29 下降。R05 host reprojection 27/27 accepted，dp/dr 中位 `0.0106 mm / 3.30e-6 rad`，25/27 残差下降；1,013,989 共同观测/83 图/34 scans，LOV `+0.0002956`，CI95 `[-0.0003065,+0.0011369]`，15 改善/18 恶化/1 不变。R06 host 6D 23/23 accepted，dp/dr 中位 `0.3496 mm / 4.10e-5 rad`；1,045,063 观测/86 图/36 scans，LOV `+0.0000439`，CI95 `[-0.0010021,+0.0016519]`，15/16/5。两组均无可辨颜色收益。
  - R01–R06 的 `play_rc=124` 为窗口超时；`launch_rc=0`，日志未见节点 -11。所有组仍使用 `MAX_FACTOR_AGE=2.0` 离线放宽，不能宣称实时时效通过；跨 run 覆盖不同，不能比较绝对 LOV。
  - **0.20 s 正常时效对照**：R07 reprojection 仅 5 accepted，LOV `+0.0000297`，CI95 `[-0.0000293,+0.0001059]`，5/6/18；R08 6D 仅 8 accepted，LOV `-0.0006739`，CI95 `[-0.0013509,+0.0000501]`，10/4/18。多数 scan 无提交修正，因此只作为覆盖率/时效证据，不把未变化样本当作算法无效或有效的强结论。
  - 结果汇总：`/home/ywj/slam_data/output/fl2_a_stage2_current_20261209/stage2_results.md` 与 `stage2_summary.json`。
  - D 协调项（ROS relay 条件表达式缺陷等）见 `/home/ywj/slam_data/output/fl2_a_stage2_current_20261209/D_COORDINATION_20261209.md`，未修改 D 文件。
- **Priority**: high
- **Depends On**: Task 8, Task 9
- **Description**:
  - 在新 overlay 先跑 `R0-dry`：reprojection、`inject=false`、`use_exposure_pose=true`、`assist_degeneracy=0`、`factor_info_scale=1`、`max_pose_gap_s` 沿用 0.25；保存 factor/诊断/轨迹/点记录。通过日志或临时只记录检查核对真实消息坐标与 stamp，不把不注入轨迹当作 pre/post 修正样本。
  - 若 dry-run 坐标和 lookup 可接受，跑 `R1-reproj`：仅将 `split.inject` 改为 true；与 R0 或同配置 6D 基线比较时明确唯一变量。必要时补 `R1-6d` 同窗口 6D 对照，不能复用旧 A3 的覆盖/版本作严格单变量对照。
  - 记录 LIO scan/image 间隔、Guard skip、pose lookup、used/outliers、H/b/dx/applied、轨迹跳变与退出状态；复用评价器完成精确键 pre/post 配对、块 CI、覆盖及共同 scan 比较。输入稀疏则标 degraded。
  - 若发现 weight/Huber 双重计算的明确证据，只允许另起一个单变量组，不与 R1 混合；最多两个后续权重/时基补救组。
- **Acceptance Criteria Addressed**: AC-7, AC-8, AC-9, AC-11
- **Test Requirements**:
  - `rule` TR-10.1: R0/R1 manifest 含完整参数 diff、source/binary hash、domain/CPU、bag 窗口、实际速率和节点退出状态；无 source 过滤错误。
  - `rule` TR-10.2: dry-run 至少核验一个真实因子的 obs 数、曝光时间、K、T_wl/T_lc 和投影；不满足则停止注入并回到修复。
  - `rubric` TR-10.3: 在线证据链质量；scale 1–5；anchors 同 AC-9；threshold >=4，样本/覆盖不足时只能给 evidence-limited 评分并明确不可证明改善。
  - `rule` TR-10.4: 配对使用精确 `(sequence, local_point_index, image_index)`，报告共同观测/scan/image、UV、LOV/RGB、CI、覆盖和失败原因；不同覆盖的绝对 LOV 不直接排名。

## Task 11: 依据证据执行一个深度/地图最小修复或停止方向
- **Status**: `completed`
- **Completion Evidence**:
  - R02 的 123 个 A snapshot 中 39 帧有深度统计；合计 tracked=5450、detected=234、depth_valid=1002（local_map=637、sweep=30、recent_anchor=335）、reproj_candidates=672、pixel_outliers=330、blocks=645。其余 78 帧拒绝为 `future_pose_gap`、6 帧 `pose_interpolation_gap`，说明主要覆盖损失仍在图像/位姿可用性，而不是已证明的深度公式错误。
  - 本轮没有新的、可复现且定位到具体实现行的深度/地图确定性缺陷；因此**未修改深度、地图、KLT、RMSE、condition 或权重**，停止继续扫参。330/672 的像素外点与 39/123 的深度有效帧值得后续研究，但不足以在无失败回归测试时安全改算法。
  - 明确限制：`depth_missing/behind_camera` 尚未从 `ReprojectionBuildStats` 接入 CSV，不能把这两项当作 0；`pose_clamped` 的历史字段也不能单独证明实际使用了旧位姿，需结合 `pose_ok/pose_oldest/pose_newest` 与等待逻辑。
- **Priority**: medium
- **Depends On**: Task 10
- **Description**:
  - 汇总 R0/R1 的 valid depth、depth source、像素门限、blocks、gate、宿主 residual/outlier 与地图/缓存指标；阅读对应实现，区分“没有几何”“错误关联”“地图陈旧/稀疏”“外参/时间偏差”“宿主权重/更新限制”。
  - 只有定位到可复现且影响正确性的实现缺陷时，才增加最小失败测试、修复并跑一个回归复测；否则输出 stop decision 和下一项单变量实验，不修改算法。
- **Acceptance Criteria Addressed**: AC-10
- **Test Requirements**:
  - `rule` TR-11.1: 结论必须引用诊断字段/源码行；缺失数据标 null，不把未统计的 depth 拒绝当成 0。
  - `rule` TR-11.2: 若改代码，只改一个已定位问题，修复前测试失败、修复后通过，并完成同窗口配对复测；若不改，明确“未发现可安全修改的确定性缺陷”及理由。
  - `rule` TR-11.3: 不批量放宽 depth/search/RMSE/condition/KLT 门限，不继续增大 info scale。

## Task 12: 汇总阶段二结果并完成独立 Review R2
- **Status**: `completed`
- **Completion Evidence**:
  - `stage2_results.md`、`stage2_summary.json`、运行脚本和颜色汇总已保存，旧 `results.md` 已追加阶段二链接与摘要。
  - 全新只读 Review R2 已执行：数值/CI 重算一致，AC-7/AC-9/AC-10 通过，AC-9 rubric 4/5；AC-8 因 `lio_sequence` 字段语义失败，AC-11 因该 action 未闭环而未通过。
  - R2 结果为 `fail`；唯一代码 actionable 已在用户确认后于 A 专用 exporter 修复。
  - fresh Review R3 结果为 `pass`：AC-7–AC-11 全部通过，AC-9 rubric 4/5，无 actionable finding；审查者直接运行 VFA 测试并验证 hash 5/5。详见 `review.md`。阶段二结束，保留短窗/degraded、2 s 离线放宽及少量 0.20 s accepted 的限制。
- **Priority**: medium
- **Depends On**: Task 10, Task 11
- **Description**:
  - 在新输出目录写 `stage2_results.md` 和机器可读 `stage2_summary.json`，并在旧 `results.md` 追加简洁阶段二链接/结论；保存运行脚本和评价命令。
  - 核对所有数字、代码 diff、source/binary hash、测试、进程与输出目录；由全新只读审查者按 AC-7–AC-11 和 TR-7–TR-11 复核。
- **Acceptance Criteria Addressed**: AC-9, AC-10, AC-11
- **Test Requirements**:
  - `rule` TR-12.1: 报告区分 dry-run/inject、6D/reproj、健康/degraded、同覆盖/不同覆盖、proxy/native 和无真值限制；所有关键数字可由 JSON/CSV 重算。
  - `rule` TR-12.2: 无残留本轮进程、无旧 runs 覆盖、无未说明的他人文件修改；未运行测试与 SIGINT 问题明确记录。
  - `rubric` TR-12.3: 结论和后续建议可执行性；scale 1–5；1=只列实验现象，3=能判断接入成败，5=有坐标/时基/残差/配对证据、停止条件、回归风险和下一步；threshold >=4。

---

# 阶段三：复用 FL2 状态与几何信息 - 实施计划

## Task 13: 冻结阶段三基线并建立 FL2 信息矩阵
- **Status**: `completed`
- **Completion Evidence**:
  - 新输出根为 `/home/ywj/slam_data/output/fl2_a_stage3_20261210/`；`source/` 保存初始 Git status/diff、8 个核心文件 SHA256、D overlay 来源、进程和磁盘概况，未覆盖阶段二产物。
  - `FL2_INFORMATION_MATRIX.md` 覆盖 AC-12 六类及额外图像调度状态，逐项区分 T_wi/T_wl、pre-LIO propagated pose、post-LIO、6/18/19 维协方差、点元数据和 VIO 进程私有量；未知项未用默认零值代替。
  - 最终构建/测试入口为 `build_and_test.sh`，日志在 `logs/`。最终结果 VFA 2/2、A 4/4、D 只读 4/4，共 10/10 通过，标记 `STAGE3_BASELINE_BUILD_AND_TEST_OK`。
  - TR-13.1 通过：矩阵含 producer、字段/topic、语义、A 消费点和边界。TR-13.2 通过：本阶段写入限于 A/A 专用 VFA、输出分析脚本和 spec/tasks；`factor_adapter.hpp` 当前 SHA256 与阶段二记录一致（`7cb27524…`），D 通用源码/launch/消息最终 hash 另存 `source/d_generic_final_sha256.txt`。TR-13.3 通过：依赖可构建；整包 VFA 的 B exporter 曾被既有 B 头/源不一致阻断，因此最终脚本只构建本任务的 A exporter 与 VFA 测试目标，B 阻断单独披露，未修改 B。
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 新建 `/home/ywj/slam_data/output/fl2_a_stage3_20261210/`，保存目标 A/VFA 文件初始 hash、当前 Git status、D generic overlay 来源、构建/测试入口、进程与资源概况；不覆盖阶段二产物。
  - 按 producer→消息字段/topic→A 当前消费点→时间/坐标/前后验语义→可辅助环节，盘点 IMU 传播、速度/bias/重力、19 维/6 维协方差、`image_cut_time/pose_time`、点法向与两类点协方差、退化签名、FL2 VIO 视觉地图/patch/残差/H。
  - 区分 D 已有可直接订阅/参数启用的能力与 VIO 进程私有信息；为后者写最小只读导出协调草案，不在本任务修改 D。
  - 先运行现有 A snapshot/color lookup/VFA/snapshot retry 和 D split types/depth/vio match 测试，确认阶段三起点。
- **Acceptance Criteria Addressed**: AC-12, AC-17
- **Test Requirements**:
  - `rule` TR-13.1: 信息矩阵至少覆盖 AC-12 六类，每项有文件/行号或运行时 topic 证据；不可用语义标 unknown/null，不能把默认零值当有效数据。
  - `rule` TR-13.2: manifest 含 source/binary hash、overlay、测试退出码和输出目录；未修改 D 通用文件、统一消息或他人代码。
  - `rule` TR-13.3: 现有相关测试有最终结果；若当前依赖无法构建，记录具体阻断并停止后续在线实验，不混用旧冻结库。

## Task 14: 验证并接入 IMU 传播位姿，补齐端到端时效漏斗
- **Status**: `completed`
- **Completion Evidence**:
  - 新增默认关闭的 `a_export.use_imu_propagation` 等参数；`imu_pose_mapping.hpp` 处理非单位 `T_il`，`body=imu` 时 T_wl=T_wi·T_il，`body=lidar` 不重复乘外参。VFA 测试覆盖非单位外参和 lidar 分支并通过。
  - `FuturePoseBuffer` 只接收最新后验之后的传播样本；新后验清空传播段，重复/乱序/陈旧后验不降低水位，缺失/过新返回等待而非 clamp；最多 400 样本，传播轨迹不进入着色/后验历史。`test_future_pose_buffer` 覆盖插值、外推限制、NaN、乱序和后验重置并通过。
  - R11 接收 580 条传播样本（最初 15 条等待 T_il），87 snapshots、79 pose OK、76 个 IMU source；R12 为正式单变量基线，100 snapshots、55 future gap、33 published。共同 exposure 55，两组均 pose OK 23；23 对中队列等待差（R11−R12）中位 −239.01 ms、22 降 1 升。RMSE 差中位 +0.20988 px（8 降 15 升），depth_valid 差中位 +8（19 增 2 减 2 不变），只报告原始方向，不把 depth 增加直接标为更好。证据：`R11_R12_paired_exposure.json`、`stage3_summary.json`。
  - R13 验证宿主现有传播开关：31/31 evaluated-only 为 pose_status=0、pose_source=1、image_pose_age_ms=0。跨进程 publish→host 墙钟延迟未测量，按 TR-14.2 留空；image 队列等待/处理耗时、pose lookup、snapshot 和 host debug 已按 exposure stamp 关联。
  - 传播语义：严格同 stamp 近零样本与源码证明 T_wi；插值到 LIO 后验时刻的 25 帧 dp 中位 6.93 cm、dr 0.554°，但该差异包含 pre-LIO 传播与 post-LIO 校正，不称为传播误差或精度。证据：`R11_propagation_semantics.json`。
  - TR-14.1/14.2/14.3 通过；TR-14.4 自评 4/5（有坐标/异常顺序回归、逐曝光关联和宿主接受证据；未获得跨进程统一墙钟与完整网络接收延迟，且短窗覆盖波动）。
- **Priority**: high
- **Depends On**: Task 13
- **Description**:
  - 回放/短窗检查 `/LIVO2/imu_propagate` 的实际开关、频率、时间戳和姿态/位置语义，并比较同刻 `LioState.propagated_pose`、post-LIO `lidar_pose` 与 `image_cut_time`；只在证据支持时确定使用策略。
  - 在 A 专用 exporter 增加可选传播位姿订阅，默认关闭；明确 `T_wi→T_wl` 使用当前有效 `T_il`、样本 stamp、来源和有效性。传播样本使用独立缓存/水位，不得覆盖 post-LIO 锚点或允许旧传播样本回退污染最新状态。
  - 优先只在曝光时刻晚于最新 LIO 后验时以传播位姿补未来段；历史空洞是否可用跨 EKF 更新的传播样本，须由回归和实测另行证明，不默认跨更新拼接。失效时回退原路径并记录 `imu_missing/stale/out_of_order` 等原因。
  - 为图像接收、入队/抽帧、开始处理、位姿查询、快照、发布和宿主接收补充可关联的时间戳/延迟字段；按 `exposure_stamp` 对齐，不使用 A/LIO/publication sequence 互相替代。
  - 用合成位姿覆盖非单位外参、重复/乱序/陈旧样本、LIO 更新后传播缓存重置和缺失回退，再串行跑一组同窗口基线与一组仅启用传播的 A/B。
- **Acceptance Criteria Addressed**: AC-13, AC-17
- **Test Requirements**:
  - `rule` TR-14.1: 新纯函数/转换测试证明非单位 `T_il`、stamp 和坐标系正确；乱序/重复/陈旧/缺失样本不会降低最新水位或冒充 post-LIO，默认路径结果不变。
  - `rule` TR-14.2: 在线日志同时给出 image→pose→snapshot→publish→host 的可获得计数和延迟；无法测量的队列阶段留空，宿主侧沿用既有 debug 字段。
  - `rule` TR-14.3: A/B 唯一主要变量为传播位姿源，报告 `future_pose_gap`、`pose_interpolation_gap`、有效快照、published、lookup、accepted、age 和端到端延迟；高频 topic 缺失或样本不足时标 degraded/blocked，不宣称改善。
  - `rubric` TR-14.4: 时基结论可信度；scale 1–5；1=只看订阅存在，3=有转换测试和覆盖计数但缺延迟闭环，5=有语义核验、异常顺序回归、逐曝光时间戳及宿主接受/时效对照；threshold >=4。

## Task 15: 解释小 dx 并验证现有全状态耦合是否安全
- **Status**: `completed`
- **Completion Evidence**:
  - A CSV 以 append-only 方式扩展到 48 列，新增 H 范数/特征值、b 范数、预测 dx、pose/队列和分类深度外点；旧列名与顺序不变。`VisualUpdate::solveRegularized6D()` 让诊断与真实 A 更新共用质量、方向先验、阻尼和 H dx=−b 求解。
  - `test_visual_update` 用已知 6×6 对角 H/b 验证解析解、quality=0 下限、NaN/非 6 维/inf 拒绝、零 H 先验正则化、方向先验，以及 `apply()` 的 min_constraints/拒绝模式/max-dx 门控；最终通过。`test_analysis_correlation.py` 验证精确 stamp、accepted 分组和 NaN/缺失→null，输出 `ANALYZE_SYNTHETIC_PASS`。
  - 有效 accepted 证据使用未受重构影响的 R15：31/31 与宿主 exposure stamp 精确匹配，全部 accepted、limited=0、iterations=1；A 位置 dx 中位 2.625 mm，宿主位置 dx 中位 46.52 µm、旋转 13.91 µrad；宿主 P0_p0 中位 9.34e-7、P0_r0 1.06e-7，H_host 中位 1.81e5、b_host 427.87，首次 b·dx 和 dxᵀHdx 均有记录。A 预测/实际位置 dx 比值中位约 0.999995。结论：A 视觉线性化增量并不为零，宿主小 dx 与强先验/两阶段参数化和信息量一致；无证据表明限幅或单次迭代截断是唯一根因。证据：`R15_numeric_chain.json`。
  - R14 full-state evaluate-only 24 条均 evaluated-only，速度/bias/重力 dx 非零；R15 同开关注入 31 条 accepted、0 rejected、limited=0，速度 dx 中位 1.75e-4 m/s、bg 6.45e-6 rad/s、ba 5.77e-5 m/s²、gravity 4.20e-8，未见协方差失败或节点崩溃。R15 颜色配对仅作该组结果：LOV 均值差 +0.000522，block5 95% CI [−0.000137,+0.001476]，跨 0；不支持默认启用 full-state。
  - TR-15.1/15.2/15.3 通过。中间重构曾漏掉 min_constraints 门控，已恢复并加回归；核对实际配置阈值为 8，R15/R16/R17 accepted 帧的 blocks 最小分别为 8/9/9，均满足阈值，该遗漏未改变在线接受决策，详见 `INVALIDATED_RUNS.json` 的更正记录。
- **Priority**: high
- **Depends On**: Task 13；可与 Task 14 的离线分析并行，但在线实验必须串行
- **Description**:
  - 在 A 诊断或独立信息 CSV 中以 append-only 方式补充 H 范数/归一化特征值或秩代理、b 范数、有效观测空间分布/深度范围和求解 dx；保持既有列名兼容，未计算字段为空。
  - 写输出目录内的最小关联脚本，以 `factor_stamp==exposure_stamp` 关联 A 与宿主日志，汇总 variance/weight、P0 位姿对角、H_host/b_host、信息 cap、预测 delta、实际 dx、迭代、限幅和协方差；不能用序号跨日志 join。
  - 先判断小 dx 来自小残差/低权重、弱几何、P0 过紧、cap、pose-only 截断还是提交限幅。只有证据指向跨状态耦合且 D 现有测试支持时，才使用 `split.full_state_cross_coupling=true` 先跑 evaluate-only，再决定是否允许一个注入组。
  - 不修改 H/b 符号、不增大 `factor_info_scale`、不恢复已否定的负号；若需 D 导出 H 全特征值或额外内部量，形成协调项而不改 D。
- **Acceptance Criteria Addressed**: AC-14, AC-17
- **Test Requirements**:
  - `rule` TR-15.1: 用已知 6x6 H/b 的合成用例验证新增特征/范数/关联计算；空矩阵、NaN、秩亏与未统计项有明确标记。
  - `rule` TR-15.2: 至少覆盖一个有效 accepted 样本的 A→宿主证据链，能区分数值上的“观测本身小”和“先验/更新后变小”；关键汇总可由原始 CSV 重算。
  - `rule` TR-15.3: 若运行 full-state，evaluate-only 与 inject 分开，唯一主要变量为该开关，报告 dx_vel/dx_bg/dx_ba/dx_gravity、稳定性和协方差失败；若证据不支持或测试失败，取消在线注入并记录原因。

## Task 16: 按来源核验深度与点元数据，最多修复一个确定缺陷
- **Status**: `completed`
- **Completion Evidence**:
  - A 已按 `local_map/sweep/recent_anchor` 记录深度候选/成功数和像素外点，并新增 `depth_missing/behind_camera`；未知值保持空/NaN。R11 三类深度成功计数 1252/58/930，像素外点全部落在 recent_anchor 类别；绝对数需结合各来源候选数解释，不能据此判定缓存有确定性 bug。
  - R19 LIO-only 点采样覆盖 36 帧、388,890 点：`points/world_cloud` 全部等数且 XYZ 逐项一致（≤1e-6 m），与 bridge 同一 `_pv_list` 循环的源码证据一致。normal 有效 376,105；world/body covariance 标志覆盖全部点，world/body `covariance[0]` 逐帧中位的中位分别 3.108e-4、3.502e-4；plane var 全部 finite/nonnegative 但逐帧中位均 0，且无独立 validity 标志，不能当作已证明的零方差或逐像素深度噪声。
  - `test_point_inspector.py` 用真实消息类型覆盖等序、乱序、数量不等、`has_*=false`、NaN plane variance 和空 cloud，输出 `POINT_METADATA_SYNTHETIC_PASS`。默认深度路径未因元数据记录改变。
  - 未发现可稳定复现并定位到具体实现行的深度/地图正确性缺陷，因此没有修改深度、邻域、anchor 清理、KLT、RMSE、condition 或权重，也无需修复复测。停止“凭外点绝对数改缓存”的方向；下一步若使用 covariance/normal，应先做只读取证的权重假设和独立单变量实验。
  - TR-16.1/16.2/16.3 通过；R18 首版采样器把 PointCloud2 当点数组导致回调异常，已修复并由 R19 重采，R18 不作为元数据统计证据。
- **Priority**: medium
- **Depends On**: Task 13；在线复测排在 Task 14/15 之后
- **Description**:
  - 解码并统计 `frame.points` 的 normal、world/body covariance、plane residual 的有效数量与量级，核验其与 `world_cloud` 的数量/顺序是否一致；只有同一 FL2 producer 且可证明一一对应时才关联到深度点。
  - 扩展 A 只读深度诊断，按 `local_map/sweep/recent_anchor` 分别统计候选、成功深度、前后景/一致性拒绝、像素外点、blocks 和可获得的方差/法向；记录 anchor 的真实帧号/年龄，无法获得时留空。
  - 审查世界点平均、栅格邻域、recent-anchor 缓存和坐标基准。只有发现可稳定复现、定位到具体实现行的正确性缺陷时，才先加失败回归并实施一个最小修复；元数据默认只记录，不直接改权重。
  - 若元数据本身无效或顺序不可证明，停止在“不可安全关联”，不强行按数组下标融合，不联合调整 depth/search/KLT/RMSE。
- **Acceptance Criteria Addressed**: AC-15, AC-17
- **Test Requirements**:
  - `rule` TR-16.1: 合成 frame 覆盖 points/cloud 等序、数量不等、NaN、has_*  false 和未知 plane variance；默认点云/深度结果不因诊断元数据改变。
  - `rule` TR-16.2: 分来源计数能回到逐帧记录，未知年龄/方差保持 null；结论明确区分“没有点”“深度不一致”“缓存陈旧”“像素外点”，不把缺失统计写成 0。
  - `rule` TR-16.3: 若修复，修复前回归失败、修复后通过并完成同窗口单变量复测；若不修复，记录具体源码证据、停止理由和下一项最小实验。

## Task 17: 同条件对照、配对评价与架构 go/no-go
- **Status**: `completed`
- **Completion Evidence**:
  - 正式 A 在线组严格为 R11–R17 共 7 组；R10 是 FL2 传播发布未开启的配置预检。R11/R12 为传播消费单变量 A/B，R13 验证宿主传播，R14/R15 为 full-state evaluate/inject，R16/R17 为同传播/宿主时基、full-state=false、scale=1、max_age=0.20 s 的 reprojection/6D 注入对照。
  - 最终颜色评价只使用各 run 内 `(sequence, local_point_index, image_index)` 精确共同观测和 pre/post 同点集。R15：863,159 obs/30 scans，UV 中位 0.002363 px，ΔLOV 均值 +5.216e-4，block5 95% CI [−1.365e-4,+1.476e-3]，13 改善/15 变差/2 不变；R16：903,595/31，UV 0.002230 px，ΔLOV −4.637e-4，CI [−1.366e-3,+1.431e-4]，17/14/0；R17：628,312/21，UV 0.004910 px，ΔLOV −1.361e-5，CI [−9.272e-4,+2.024e-3]，10/10/1。三组 CI 均跨 0，不能宣称颜色收益。
  - R18/R19 为 LIO-only 基线与点元数据采样；R19 pre_visual 71 行/19.20 s。R20 为同窗口 split proxy VIO：LIO 72 行/18.90 s、VIO post 39 行/17.40 s，`/vio/odom_lidar` 0 行。未获得完整原版 native VIO 对照，故不做原生 VIO 精度排名。
  - 无真值，不做 ATE；不同 run 的处理帧集合不同，不跨 run 比较绝对 LOV。所有 play_rc=124 是 40 s 窗口 `timeout` 的预期超时；A 组 launch_rc=0，所有组均无 process died/SIGSEGV。R18–R20 包装未保存 launch_rc，标 unknown；其 `open fail` 已定位为 `LIVMapper.cpp` 的本地 EVO 结果文件打开失败，不是图像 topic 中断。
  - 架构决策：**GO** 将传播位姿作为图像时刻默认候选继续保留（需显式配置与回归），因为它显著减少等待并提高有效覆盖；**NO-GO** 把当前 full-state 耦合或增大 info scale 作为默认精度方案；**HOLD** 深度/协方差加权，先建立平面方差语义与可证明噪声模型；**NEXT** 若要获得可见颜色/轨迹收益，应优先改进视觉观测与宿主更新之间的参数化、信息尺度和时基一致性，而非继续放宽门限。上述 NEXT 是后续假设，本阶段未实施。
  - TR-17.1 通过：覆盖 LIO-only、两种 A 模式、full-state 和可获得的 proxy VIO，缺失明确标注。TR-17.2 通过：精确键、共同观测、逐 scan 与 block5 CI 均保存。TR-17.3 自评 4/5：决策由机制和配对证据支持，但仅一个数据集/短窗且无真值，不能外推为普遍精度排序。
- **Priority**: medium
- **Depends On**: Task 14, Task 15, Task 16
- **Description**:
  - 在相同 bag 20–60 s、rate=0.5、标定、offset、CPU 集合、domain 规则和评价参数下串行运行：必要的 LIO-only、A6D、A reprojection，以及现有入口可运行的 FL2 VIO 或 native parity。优先使用阶段三最终代码与正常 0.20 s 时效；2 s 仅作明确标记的离线机制诊断。
  - 复用精确键 `(sequence, local_point_index, image_index)`，分别计算 run 内 pre/post LOV/UV、共同观测/图像/scan、覆盖、逐 scan 差和 5-scan block CI；跨 run 只比较机制/覆盖或共同子集，不直接比较不同覆盖的绝对 LOV。
  - 汇总图像/位姿/因子/更新延迟、accepted/dx、轨迹健康和节点退出；无真值不做 ATE 排名。若 VIO 只有稀疏 proxy，明确不能代表原生完整 VIO。
  - 给出架构决策：继续复用 IMU/协方差/点元数据、请求 D 开放特定只读接口、或在时基/覆盖/更新增益达标后进入 FL2 自身视觉地图与光度/完整状态更新。每项附 go/no-go 条件、风险和最小验证。
  - **实验预算**: Task 14 的基线+传播 A/B 共 2 组；Task 15 最多 evaluate-only+inject 2 组；Task 16 修复复测最多 1 组；最终 A6D/reproj 各 1 组。总计最多 7 个新 A 在线组（若某候选未执行，名额不转移为扫参），另允许 LIO-only 和 VIO/native parity 各 1 组；超预算须记录新证据并取得用户确认。
- **Acceptance Criteria Addressed**: AC-16, AC-17
- **Test Requirements**:
  - `rule` TR-17.1: 每组 manifest 完整，节点退出和 LIO/图像健康度有记录；空轨迹、0 因子或输入稀疏不得记为 0 误差/精度持平。
  - `rule` TR-17.2: 配对键、共同样本、覆盖、CI 和 run 内/跨 run 标签经脚本校验；缺失的 LIO/VIO 对照明确列为 evidence-limited。
  - `rubric` TR-17.3: 对照与架构建议质量；scale 1–5；anchors 同 AC-16；threshold >=4。自评须列出未完成对照和不能外推的结论。

## Task 18: 阶段三结果交付、回归核对与独立 Review R4
- **Status**: `in_progress`（R5 修复后待 R6；标题保留历史 R4，实际执行多轮 fresh review）
- **Priority**: medium
- **Depends On**: Task 17
- **Description**:
  - 在新输出根保存 `stage3_results.md`、机器可读 `stage3_summary.json`、配置/命令/hash、信息矩阵、关联脚本和证据索引；在阶段二结果文档末尾追加简洁的阶段三链接/结论，不修改历史数字。
  - 核对所有修改文件仅限 A 专用 exporter/adapter、A pipeline/测试、新输出分析脚本与本 spec/tasks；列出 D 协调项（如有），不得声称已修改 D。
  - 运行受影响 A/VFA 测试及可运行的 D 只读测试，核对 source/binary hash、Git diff/status、进程与输出目录；保留 FL2 已知 SIGINT 或其他实际异常。
  - 队列清空后由全新只读审查者按 AC-12–AC-17 和 TR-13–TR-17 执行 Review R4；若有 actionable finding，先物化为 issue 并修复，再由 fresh reviewer 复审。
- **Acceptance Criteria Addressed**: AC-12, AC-13, AC-14, AC-15, AC-16, AC-17
- **Test Requirements**:
  - `rule` TR-18.1: 报告关键计数、dx、LOV/CI 和结论均可追溯至 JSON/CSV/日志；默认开关、实验开关、degraded/blocked、proxy/native 和无真值限制明确。
  - `rule` TR-18.2: 无旧结果覆盖、无本轮残留进程、无未说明的 D/他人文件修改；未运行测试和未冻结 ELF 逐项披露。
  - `rubric` TR-18.3: 交付可复跑性和建议可执行性；scale 1–5；1=只有结论，3=有脚本/数字但接口决策模糊，5=命令、hash、schema、限制、D 协调契约和下一步 go/no-go 均完整；threshold >=4。

## Issue I-1: 修正 pose6d 宿主 H/b 字段语义与 R17 数字链
- **Status**: `completed`
- **Completion Evidence**:
  - `analyze_stage3.py` 现将 `H_host_norm/b_host_norm` 映射为真正变换并缩放后送入更新的 `host_H_norm/host_b_norm`；原 `H_norm/b_norm` 保留为 `host_acc_*`（图像参数、缩放前累加量）。pose6d 的 `obs_in=0, raw=0, host 非零` 被标为 `not_computed_pose6d` 并置 null，不再冒充实测 0。
  - `test_analysis_correlation.py` 新增 reproj/pose6d 两行已知值回归，验证 host 选择、raw 保留/N/A 和缺失 null，输出 `ANALYZE_SYNTHETIC_PASS`。
  - R17 numeric chain 已重算：host H 中位 603,363.65、b 271.497；R15/R16 也统一为 host 字段语义。原始 CSV、关联 JSON 和 `R*_numeric_chain.json` 可直接回溯；未重跑 ROS，未改变 dx/LOV。
  - TR-I-1.1、TR-I-1.2 通过。
- **Priority**: medium
- **Depends On**: Task 15, Task 17
- **Discovered By**: Review R4 / A3-R4-1
- **Description**:
  - `analyze_stage3.py` 将宿主 `H_norm/b_norm` 当作所有模式的有效 H/b；pose6d 的 raw acc 字段为未计算的 0，真实宿主量在 `H_host_norm/b_host_norm`。需要按模式/字段语义区分 N/A 与实测 0，并重新生成 R17 数字链和最终汇总。
- **Acceptance Criteria Addressed**: AC-14, AC-17
- **Test Requirements**:
  - `rule` TR-I-1.1: 合成 pose6d CSV（raw H/b=0、host H/b 非零）必须选择 host 字段并保留 raw 为 null/N/A；reprojection 既有映射不回归；缺失字段仍为 null。
  - `rule` TR-I-1.2: 重新生成的 R17 numeric chain 可回到原始 CSV，报告和 `stage3_final_metrics.json` 不再把 raw 0 写成宿主 H/b；无需重跑 ROS。

## Issue I-2: 补齐 anchor 年龄与分来源深度候选/一致性诊断
- **Status**: `completed`（R6 确认技术闭环；绝对 LIO sequence 仍明确不可得）
- **Completion Evidence**:
  - `FeatureDepth` 记录内部关联调用序号、成功来源 anchor 的内部序号/帧龄/曝光 stamp/秒龄，以及 local_map/sweep 的实际查询数、候选数、深度一致性拒绝数；recent_anchor 记录是否查询及 miss/stale/out-of-depth。未尝试来源保持 -1，不写成 0。pipeline 汇总每帧诊断，recent 取当前成功样本中位数。
  - 残差块新增只读 `depth_source`，build stats 统计最终返回的分来源 blocks 与重投影模型方差。FL2 per-point normal/covariance 尚未传入 `FeatureDepth`，对应 `transported_lidar_*_available=0`；模型方差不冒充点协方差。
  - CSV 在原 48 列后追加 26 列，最终 **74 列**；旧列名/顺序不变。`test_factor_snapshot` 覆盖 local_map/sweep/recent 成功、无候选/miss、stale、out-of-depth、behind、一致性拒绝、未查询来源 -1、已知 exposure stamp 的 anchor 年龄/秒龄和分来源 blocks；输出 `DEPTH_PROVENANCE_PASS`。`test_diagnostic_schema.py` 验证 74 列、唯一列名、旧 48 列精确前缀及 stamp 字段序列化。
  - R21_I2_diag_replay 是 20 s、rate=0.5、domain=232 的诊断序列化回放，不是精度对照：51 个快照，其中 42 行有有效位姿/深度统计；实测 local/sweep/recent 查询与候选、一致性拒绝、blocks、年龄均有值，未命中与未查询可区分。R21 使用 70 列中间版本；最终内部帧号与 exposure stamp 字段由最终合成测试和 74 列 schema 测试覆盖，未再占用在线实验组。R21 在 SIGINT 后出现 FL2 `Failed to create wait set` / exit -6，A 正常退出；异常已保留。
  - R5-A1 后不再把 `frame_index_` 声称为真实源帧身份：它只是 `associate()` 调用序号。跨 CSV/TUM 的稳定源标识是顶层当前 `exposure_stamp` 和新增 `anchor_exposure_stamp_median_recent`；后者是产生/缓存该视觉 anchor 的图像曝光时间，不是 LiDAR 点观测时间。绝对 LIO sequence 仍未注入并明确不可得。
  - 查询数是短路后的实际尝试特征数，不是全部 eligible 特征数，不能直接据此计算来源失败率（R5-A4 advisory）。
- **Priority**: medium
- **Depends On**: Task 16
- **Discovered By**: Review R4 / A3-R4-2
- **Description**:
  - TR-16.2 明确要求真实 anchor 帧号/年龄（不可得则 null）以及分来源候选、深度一致性拒绝计数。当前内部有 anchor `frame`，但未导出年龄，也未完整记录各来源候选和一致性失败。只补观测，不改变深度选择、阈值或地图行为。
- **Acceptance Criteria Addressed**: AC-15, AC-17
- **Test Requirements**:
  - `rule` TR-I-2.1: 合成 depth association 覆盖 local_map/sweep/recent_anchor 成功、无深度、behind/一致性失败和 anchor 年龄；计数与年龄正确，未知为 -1/NaN，不把缺失写成 0。
  - `rule` TR-I-2.2: A CSV 以追加列保存诊断，旧 48 列名称/顺序不变；单元测试通过，并用一次短回放或既有可重放输入证明新列有真实值/明确 N/A，不要求新的精度对照。
- **Notes**: 若证明某些候选/拒绝在现有接口无法无损拆分，应将对应子项标 not_available 并说明具体代码边界，不能伪造计数；任何范围缩减需 spec owner 明确接受。

## Issue I-3: R17 host 顶层汇总应用 raw N/A 规则
- **Status**: `completed`
- **Discovered By**: Review R5 / A3-R5-2
- **Completion Evidence**: `analyze_host` 按 `obs_in=0 + raw H/b=0 + host H/b>0` 识别 pose6d raw 未计算行；R17 32 行的 `H_norm/b_norm` 汇总均为 `n=0, median=null, sum=null, status=not_computed_pose6d`，新增 `H_host_norm/b_host_norm` 汇总中位分别为 603363.6498278179 / 271.4973556423158。混合 reproj/pose6d 合成测试验证只排除 pose6d 行，不误删正常 raw；`stage3_summary.json` 与最终 JSON 已重新生成。
- **Test Requirements**: `python3 test_analysis_correlation.py` 通过 `ANALYZE_SYNTHETIC_PASS`，覆盖纯 pose6d 与混合输入。

## Issue I-4: R21 额外在线回放的预算偏差披露
- **Status**: `completed`（用户已于 2026-12-10 明确追认）
- **Discovered By**: Review R5 / A3-R5-3
- **Completion Evidence**:
  - 用户原话（2026-12-10）：“追认 R21 诊断回放及预算偏差，不纳入精度对照”。该追认覆盖 R21 作为额外诊断回放及超出 Task 17 七组正式预算的流程偏差；R21 仍不进入 R11–R17 精度对照，不用于 ATE/LOV 排名。
  - `stage3_results.md`、`stage3_final_metrics.json` 的限制说明同步记录该追认；I-2 的技术证据与 R21 FL2 SIGINT 异常披露保持不变。
