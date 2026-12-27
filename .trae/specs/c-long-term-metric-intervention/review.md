# C 方案米制介入独立 Review

## Review R1（2026-12-12）

- **Result**: `fail`
- **Evidence**: 全新只读 reviewer 独立检查 scoped C/D 源码与测试、直接运行现有测试二进制、重算 `metric52full` CSV/PCD 和 `ab55off/ab56on` 窗口。完整 run 的跟踪/覆盖/健康和 PCD 内容基本可信，但多个规则型验收缺少字面要求的自动证据，且任务证据存在统计口径与二进制表述错误。
- **Checkpoint Results**:
  - [ ] AC-1 / TR-1.1：`fail`——斜 bearing 与 z/rho 有数值测试，但 rho 非有限/非正缺少直接断言（P-R1-03）。
  - [ ] AC-2 / TR-4.1：`fail`——连续两次 C reset 与一次 LIO reset 分散在不同测试；ID 回绕/进程或 estimator 重启无覆盖（P-R1-01、P-R1-02）。
  - [ ] AC-3 / TR-3.2：`fail`——全量测试通过，但默认 pipeline 不调用 pose/depth 回调、无 pose→恢复的直接断言不足（P-R1-03）。
  - [x] AC-4 / TR-3.3 / TR-7.2：`pass`，rubric **4/5**——`metric52full` 无 pool=0、最长连续失败约 0.30 s，2 次 reset 均可恢复；A/B 支持短窗机制改善，但不能外推长期稳定或精度。
  - [x] AC-5 / TR-5.1 / TR-5.3 / TR-8.1：`pass`——627 published、394 applied，最大 gap 1.2/1.8 s；完整 bag 正常结束，0 死亡/段错误/fatal/loopback；retry/旧 claim/reset 隔离测试通过。
  - [ ] AC-6 / TR-8.2：`fail`——同 run PCD 内容、长度、XYZ/RGB/hash 通过，但核验文件缺“容量上限”记录（P-R1-05）。
  - [ ] AC-7 / TR-1.2 / TR-2.2 / TR-3.1 / TR-4.2 / TR-5.2 / TR-6.1 / TR-6.2 / TR-7.1 / TR-8.3：`fail`（证据完整度 **3/5**）——TR-2.2、3.1、4.2、5.2 的直接断言不完整；深度统计和 A/B 二进制表述有误。TR-1.2、6.1、7.1 本身通过；TR-6.2 因 reviewer 遵守 B 隔离未做全仓审计，scoped 内未见反证。所有缺口由 P-R1-03/04 跟踪。
- **Findings**:
  - **P-R1-01 `actionable` / high**：同一连续“C reset×2→LIO reset”场景及旧 host/深度/因子串联未覆盖。建议 Issue I-1。
  - **P-R1-02 `actionable` / high**：AC-2 的 ID 回绕/重启未覆盖；需注入边界并验证旧 stamp、深度和代际因子不命中。建议 Issue I-2。
  - **P-R1-03 `actionable` / medium**：补齐 TR-1.1、2.2、3.1、3.2、4.2、5.2 的显式合成/数值断言。建议 Issue I-3。
  - **P-R1-04 `actionable` / medium**：更正 `tasks.md` 深度统计阶段/过滤口径；撤回 A/B 与 `metric52full` 使用同一 LIO 二进制的无依据暗示。建议 Issue I-4。
  - **P-R1-05 `actionable` / low**：补充 PCD 容量/载荷上限核验字段。建议 Issue I-5。
  - **Advisory**：native 默认 OFF 不改变已有 cache；ABI 测试不能单独证明完整 FL2 库所有目标的分配行为。Task 4 原“TR-4.1 通过”证据需撤回或重开。无真值不得报告精度提升。

## Review R0（2026-12-11，历史）

## 范围与隔离

只读审查限定在 C 米制前端、深度/rho 换算、快照结构、D 的 C exporter/adapter 与相关测试。未读取、修改或运行 B 方案及 `b_factor_exporter`，未审查其实现。审查后针对可证实的 FIFO 与外参问题做了最小修复，并重新构建、测试和完整回放。

## 已证实并修复

1. **较新图像可能越过等待中的队首**
   - 位置：`c_factor_exporter.cpp` 的 `onImage()`。
   - 触发：队首因 LIO 位姿未就绪而 Waiting，后续图像已经 Covered；旧逻辑直接 `submitMetricImage()`，可能造成图像倒序和 C 地图重置。
   - 修复：只要队列非空，新帧一律进入同一 FIFO；仅由 `processPendingMetricImages()` 在旧帧依次解决后提交。默认行为只在米制模式改变，旧路径不变。

2. **旧 retry 快照可能混用新外参**
   - 位置：`FactorSnapshot`、pipeline 快照生成、`c_factor_exporter.cpp::processSnapshot()`。
   - 触发：C 已用某代 `T_i_c` 生成 host 射线，重试期间 LIO 外参更新；旧逻辑在发布时读取当前 `T_ic_`，把旧 bearing/host 位姿与新外参组合。
   - 修复：`FactorSnapshot` 携带本次 `MetricFrameReport::T_i_c`；米制快照重试和深度查询固定使用该外参，非米制快照仍用当前外参。非有限外参明确失败。

3. **非主点射线的 z/rho 搜索范围遗漏**
   - 位置：`stereo_depth.cpp::searchDepth()`。
   - 原表达式：`rho_min=1/max_depth`、`rho_max=1/min_depth`，隐含 `bearing.z=1`。
   - 现表达式：`rho_min=bearing.z/max_depth`、`rho_max=bearing.z/min_depth`；`bearing.z<=0` 或非有限时拒绝。
   - `sliding_window.cpp` 换锚改为 `rho=bearing_new.z()/depth`。`visual_c_pipeline.cpp` 中以 `p.norm()` 为径向距离的 bootstrap `rho=1/depth` 保持不变。
   - 斜射线测试重新生成与搜索网格一致的参考图和 `rho_true`，没有放宽容差。

## 已确认但未在本轮改变

- 旧 VIO ref0 辅助路径在“外部深度有效但光度拒绝”后仍可能回退单目 stereo。该路径不属于 `lio_metric`，且 `allow_vio_depth_` 控制其是否可作为未验证深度；本轮不改变独立 C 的兼容行为。米制前端已经禁止有效 LIO 深度评分失败后被 stereo 覆盖。
- `metric23full` 在 504–512 s 的断档中，exporter 仍记录 503.999、505.899、511.199 s 快照为 `published`；D 的 `factor_trace.csv` 对 sequence 214/215 记录 `stale`，`factor.stamp-host_stamp` 分别约 -1.0 s、-0.5 s。说明该段至少包含 D 接收/处理时效问题，不能全部归因于 C 选点或 rho。未通过放宽 `max_factor_age`、匹配或内点门限掩盖。
- LIO 节点 SIGINT 后 SIGSEGV 在无 C 因子注入对照中也复现；当前证据不支持将其归因于 C 求解，但节点退出健康仍未通过验收。
- 连续两次 C reset + 一次 LIO reset 的完整集成自动化仍未补齐；现有测试覆盖 ID 不复用、外参 reset、可见性索引对齐、过期 host 和部分 retry 行为。

## 验证

- `build_c_current`：13/13 CTest 通过。
- `test_visual_adapters`、`test_snapshot_retry` 通过。
- scoped `git diff --check` 通过。
- 最终完整有效 run：`CALIGN_metric23full`，`play_rc=0`、`valid_for_parameter_comparison=true`、IMU loopback=0。
- 该 run 导出 437、accepted/applied 303，accepted 时间约 438.9–572.2 s；最大断档 7.9 s，2 次 >3 s 断档，5 次视觉失败 map reset。因此 AC-4 的长期连续性阈值不能判为通过。
- 同 run 彩色 PCD 独立重载通过：1,768,552 点、16 字节步长、payload 与 `n*stride` 精确一致、XYZ 非有限为 0、RGB 非黑为 0。SHA256 `2705d4068b0191ad9fbf3e0347518bba960d35ca5b73f8367e42d620c1c5c12d`。

结论：已修复本轮可证实的索引、深度单位、深度覆盖、队列顺序和 retry 外参一致性问题，并建立可复查证据；但“长期稳定、无长断档、节点健康”尚未达到，不能宣称全部验收完成。

## Review R2（2026-12-12）

- **Result**: `fail`
- **范围与方法**：全新独立 reviewer 只读检查 spec/tasks/R1、最终 C/D 源码与测试，并以只读 Python 复算 `CALIGN_metric57final`、`CALIGN_metric52full` 的 CSV/log/TUM/PCD。未修改 tasks、源码、JSON 或其他证据，未构建、回放、运行节点，未接触方案 B。R1 原文保留。
- **总评**：最终完整 run 的导出/applied 时间覆盖、跟踪恢复、节点健康及同 run PCD 基本可信；但 R1 后两项规则型整改仍有关键断言未按字面成立，深度统计仍有可复算的归因错误。最新结论为 **FAIL，Task 8 不得关闭**。

### Findings

- **P-R2-01 `actionable` / high：连续 reset 链与 C restart 的“同 key 新 payload”断言无效。**
  - 位置：`solution_d_fastlivo2/ws_src/visual_factor_adapters/tests/test_lio_reset_export.cpp:199-223`、`:365-387`；违反 AC-2/AC-5、TR-4.1、TR-I-1.2、TR-I-2.2。
  - 连续 C reset×2→LIO reset 段中，旧 snapshot key 为 `{stamp=40,sequence=700}`，手工 claim 却为 `{41,701}`，新 snapshot 又为 `{40,701}`。旧 claim 的迟到 completion 与新 payload key 不同，不能证明“同 stamp/sequence/key 新 payload 不被删除”。C restart 段的旧 snapshot/claim/new snapshot 分别为 `{40,500}`、`{41,501}`、`{10,1}`，同样不匹配。
  - 通用 LIO reset 用例 `test_lio_reset_export.cpp:333-350` 与 `test_snapshot_retry.cpp:308-316` 确有精确同 key 防护，故不是所有同 key 测试均缺失；但它们不能替代 I-1 指定的同一连续 C reset×2→LIO reset 场景及 I-2 的 C restart 场景。
  - 建议：从同一真实 `onSnapshot` 流程取得 payload/claim key，或为手工 claim 预置完全对应的旧 payload；reset/restart 后以相同 key 写入新代际 payload，再投递旧 claim 的迟到 terminal，明确断言新 payload 和 retry 状态均存活。同时直接断言 restart 后 C map 高水位允许新代际 snapshot，且连续 LIO history 保留。

- **P-R2-02 `actionable` / medium：TR-3.1/TR-I-3.3 未完整覆盖尺度变化下的深度初始化与导出像素。**
  - 位置：`solution_c_high_precision_vio/super_livo_visual_c/tests/test_reprojection_factor.cpp:158-185`；违反 TR-3.1、TR-I-3.3，影响 AC-7。
  - 该用例直接调用重投影函数并手工设置 `rho=base_rho/scale`，只证明投影公式的尺度不变性；没有让尺度变化的 LIO 位姿和外部 z 进入真实前端建点/深度初始化，也没有串联 exporter 检查 `rho/z/point_w/uv`。`test_external_depth.cpp` 的斜射线换算和 `test_adapters.cpp` 的固定数值消息契约不能替代这一连续尺度序列。
  - 建议：以同一合成场景运行 scale=0.5/2/7.5 的前端初始化，断言 z/rho/世界点按米制尺度一致变化、当前像素不变，再经导出适配检查实际消息字段。

- **P-R2-03 `actionable` / low：cmf 深度差额被错误归因于“后续参考/一致性过滤”。**
  - 位置：`tasks.md:271`、`CALIGN_metric57final/tracking_continuity.json:190`；同类表述也见于 `tasks.md:172` 的 52full 段。违反 TR-I-4.1。
  - 57final 原始 external CSV 复算：233,982 queries＝164,310 no-projection-hit＋69,672 valid；valid 中 z>30 为 81，z<0.4、非有限 z、坏 variance 均为 0，故 cmf hit=69,672−81=69,591。源码 `metric_tracking.cpp:196-227` 中 `external_hits` 在范围检查后、光度参考评分前递增，后续参考拒绝不会扣减该计数；exporter 的 depth-ratio 一致性过滤也不属于此阶段。
  - 52full 同样为 254,401＝176,753 no-hit＋77,648 valid，z>30=104、z<0.4/坏 variance=0，cmf hit=77,544，不存在额外数值差额可归因于参考过滤。
  - 建议：改为“原始 external valid 经 C 深度范围门后的 cmf hit，统计于光度参考验收之前，不等于最终建点数或 export depth hit”，并同步更正 JSON 的 reconciliation 文案。

### AC/TR 状态

- **AC-1 / TR-1.1：pass。** `test_external_depth.cpp:103-133` 直接覆盖非单位 bearing、合法斜射线及非正/非有限 z；`test_reprojection_factor.cpp:100-156` 覆盖 rho=0/负/NaN/Inf、无效 bearing 及 gate/linearize 入口。
- **AC-2：暂不 pass。** ID 耗尽测试 `test_metric_tracking.cpp:451-480` 在 signed overflow 前 reset、推进 map generation 并以新代际低 ID 重建；C map 链和 LIO generation 隔离有实质断言。但 TR-4.1/I-1.2/I-2.2 的同链同 key completion 证据由 P-R2-01 阻断。
- **AC-3 / TR-3.2：pass。** `test_metric_tracking.cpp:627-725` 分别断言默认模式 pose/depth 回调零调用，以及无 pose 时无深度查询/空 snapshot、恢复后产生非空新 snapshot。
- **AC-4 / TR-3.3 / TR-7.2：pass，rubric 4/5。** 57final 无 pool=0，最长连续 track-fail 约 0.20 s，2 次视觉失败 reset 均约 0.10 s 恢复；仍有 36 个 track-fail 帧和 3 次 queue-drop，不给 5 分。未发现放宽匹配、内点或深度门限的证据。
- **AC-5 / TR-5.1 / TR-5.3 / TR-8.1：pass。** 完整 bag 自然播放，published/applied 覆盖前中后段，最大 gap 低于 10 s；retry、旧 claim、reset 和重复 completion 的底层测试存在。消息本身没有 map/LIO generation 字段，本审查未谎称有；代际隔离由 snapshot、retry/claim、high-water 与 reset 状态层承担。
- **AC-6 / TR-8.2 / TR-I-5.1：pass。** 57final 与 52full 的 header 声明容量、实际 payload、XYZ/RGB、width×height 和 SHA 均独立复算一致。
- **AC-7：暂不 pass，rubric 3/5。** TR-2.2/TR-5.2 的已知位姿、非单位外参/bearing、C/D 投影及实际 VisualFactor 字段断言充分；TR-4.2 对空金字塔、过期/超基线 host、不可见点及恢复有直接断言；TR-1.2、TR-6.1、TR-7.1 未见阻断。TR-3.1 由 P-R2-02 阻断，TR-I-4.1 由 P-R2-03 阻断，TR-8.3 尚待本 R2 问题关闭。TR-6.2 仅完成 scoped 核对，未做全仓/B 审计。

### 已独立核验的运行与测试证据

- **57final 覆盖**：`c_export_trace.csv` 594 行全部 published且有观测；`factor_trace.csv` 380 applied＋12 stale。published 首末 946685438.299665–946685572.799966，最大 gap 1.699833 s；applied 按 host stamp 首末 946685438.799310–946685572.799966，最大 gap 1.900321 s；两者 >3 s/>10 s 分别为 0/0。export 汇总 119,591 observations、107,264 depth_hit、12,327 depth_miss。
- **57final 跟踪/轨迹/健康**：630 个 cmf 帧、594 个 ok>0、new points=19,925；2 次 map reset。post-visual TUM 833 行、135.000 s、最大速度 1.19199 m/s、终点约 (-0.02228,0.03795,-0.01083) m。nodes.log 为 0 段错误、0 IMU loopback、3 次 queue-drop；manifest `play_rc=0`、`launch_wait_rc=0`。这些轨迹数字只用于健康/连续性，不是 C 精度或 ATE。
- **57final PCD**：POINTS=WIDTH=2,333,730、HEIGHT=1，FIELDS=x y z rgb，SIZE=4 4 4 4、TYPE=F F F U、COUNT=1；point_step=16，payload=37,339,680=n×16，file bytes=37,339,866；XYZ finite=2,333,730，RGB nonblack=2,333,730；SHA256 `5a20f63ebee950718d3ab7bbf32905074c3bf793a12d332d6f96fe7b70d24f7c`。
- **52full PCD**：2,430,404 点、16 B/point、payload=38,886,464=n×16，XYZ/RGB 全部有效，SHA256 `bfcbff2f94cb2c75b364861aedbd0e61bbfcf131a988e384115ef0df3fa1159f`，与 R1 容量整改记录一致。
- **测试/构建证据**：最终 `build_c_final` 的 13 个 gtest XML 合计 57 cases、0 failure/error；C 13/13、D `test_split_types`＋`test_depth_service` 2/2、C-only exporter 3/3 为实现者报告，本 R2 未重新执行。`final_diff_check.txt` 与 `final_remediation_diff_check.txt` 为空；`final_remediation_ldd_r.txt` 未见 undefined symbol/not found。manifest 中当前 `c_factor_exporter.cpp`、`visual_c_pipeline.cpp`、`stereo_depth.cpp` SHA 与工作区文件一致。

### 任务状态与未验证限制

- Task 1、2、5、6 可维持 completed；Task 3 的 TR-3.1、Task 4 的 TR-4.1 需补齐上述证据后再关闭；Task 7 可维持 completed（4/5）；**Task 8 保持 `in_progress`，R2 通过且无 actionable finding 前不得关闭**。
- 57final 没有本次 `/proc/<pid>/exe` 权威记录，磁盘 portable LIO ELF 哈希只能称候选/实际路径 ELF 哈希；manifest 的默认 overlay 行不是实际进程证明。
- `run_summary.json` 的 C tracking=0 是未解析当前 cmf 格式的已知缺陷；跟踪结论来自独立重算和 `tracking_continuity.json`，不得引用该零值。
- `vfa_final` 是 Release C-only 隔离构建，不是原工作区全方案构建；A/B 两组实际 LIO 二进制未由 `/proc` 证实，也不能声称与 52full/57final 同一版本。R1 后代码变化使旧 A/B 不等同 57final。
- `CALIGN_metric56final` 为无效 Debug/误传配置诊断，不能作为通过证据；3 次 queue-drop 不得写成零丢帧。
- 无真值，不接受 ATE、绝对精度或精度提升宣称；before/after 残差仅是通过门控后的非配对统计。PCD“容量”仅指 header 声明点数×point_step，不是传感器或体素理论上限。

## Review R3（2026-12-12）

- **Result**: `pass`
- **范围与方法**：全新独立 Reviewer 只读检查当前 C/D 源码、测试、spec/tasks/R1/R2 与最终 run 证据，并以只读 Python 复算 CSV、cmf 日志和 PCD。未修改源码、tasks、README、JSON 或其他证据，未构建、回放、运行节点，未接触方案 B。R1/R2 原文保留。
- **最终结论**：**PASS，无 P-R3 findings。** R2 的三项阻断均已由当前源码和最新测试记录闭合；R1 P-R1-01～05 的规则型证据缺口也已补齐。**AC-4=4/5，AC-7=4/5，可关闭 Task 8。** 该结论仅覆盖本 spec 的机制连续性、交付与证据透明度，不外推多场景长期稳定性或轨迹精度。

### R2 三项复核

- **P-R2-01：已闭合。** `test_lio_reset_export.cpp` 的 `claimFromBatch()` 从真实 retry batch 取得 claim；`payloadMatchesClaimForTest()` 通过 `retry_snapshots_.contains(claim.key, claim.generation)` 按 key+generation 查询。连续 C reset×2→LIO reset 链先由真实 `onSnapshot` 生成并取得 `{40,700}` 旧 claim，reset 后以完全相同 `{stamp=40,sequence=700}` 的新代际 snapshot 取得不同 queue generation 的新 claim；旧 completion 后新 payload 仍匹配且新 claim active。C restart 用例真实制造 seq=500/map=20 在途，再以 seq=1/map=1 同时回退触发 restart，恢复至同 seq=500 后执行同 key 检查，并保留连续 LIO history。`require()` 失败会抛异常并使测试返回失败，不是空过。
- **P-R2-02：已闭合。** `testMetricScaleInitializationAndExport` 对 0.5/2/7.5 均运行真实 `MetricFrontend` 的位姿/深度回调、建点、跟踪和 snapshot，再经真实 exporter、LIO history、`processForTest` 与 ROS 订阅接收实际 `VisualFactor`。每尺度至少 12 条观测，跨尺度公共 ID≥12；以 s0=0.5、relative=s/s0 断言 `rho≈rho0/relative`、`p_w≈relative*p_w0`，并比较前端和消息 uv（差 <0.08 px）。无 scan 时保留 C 的 metric rho，消息为 `depth_source=metric_stereo`、`depth_valid=false`，与该路径实现一致；未要求消息不存在的 rho 或 map/LIO generation 字段。
- **P-R2-03：已闭合。** `metric_tracking.cpp` 中 `external_hits` 在 `checkExternalMetricDepth` 的有限性、范围、射线检查后及光度参考评分前递增。独立复算：57final 为 233,982 queries＝164,310 no-projection-hit＋69,672 valid，其中 81 个 z>30 m，z<0.4、非有限/不可解析均为 0，故 hit=69,672−81=69,591，未解释差额 0；52full 为 254,401＝176,753＋77,648，104 个 z>30 m，故 hit=77,544，差额 0。当前分析器、JSON、tasks 与 README 均明确：该值不是最终建点数，也不包含后续 reference 或 export consistency 过滤；export observations/depth hit 另按发布快照统计。

### AC、run 与测试证据

- **AC-1～3：pass。** 非单位 bearing、非法 rho/z、默认路径零回调、无 pose 阻断及恢复均有直接测试。**AC-5：pass。** 57final 的 594 export 行均 published 且有观测，factor trace 为 380 applied＋12 stale；published/applied 最大 gap 分别为 1.699833/1.900321 s，>3 s 与 >10 s 均为 0，前中后段均有覆盖。**AC-6：pass。**
- **AC-4 / TR-3.3 / TR-7.2：4/5。** 630 个 cmf 帧中 pool=0 为 0，最长连续 track-fail 约 0.20 s；2 次视觉失败 map reset 均约 0.10 s 恢复。保留 36 个 track-fail 帧、3 次 queue-drop 与场景/几何拒绝，因此不给 5 分；未见放宽匹配、内点、深度或时效门限。
- **AC-7 / TR-8.3：4/5。** 同 run 原始 CSV、日志、配置、覆盖、深度口径、轨迹健康、PCD 容量/hash 与独立复算可复查，R1/R2 证据问题已更正；扣分来自下述既有 provenance 与真值边界，而非新发现的归因矛盾。Task 1、2、5、6 可维持 completed，Task 3/4 的相关 TR 可随 R2 项关闭，Task 7 维持 completed，**Task 8 可关闭，但本 reviewer 未代改 tasks.md**。
- **57final 健康与覆盖**：完整 bag 自然播放，`play_rc=0`、`launch_wait_rc=0`，0 死亡/段错误/fatal/IMU loopback；nodes.log 确有 3 次 `[queue-drop]`，不得写成零丢帧。轨迹仅用于同 run 健康/连续性检查。
- **57final PCD**：独立复算 POINTS=WIDTH=2,333,730、HEIGHT=1、point_step=16，声明容量与实际 payload 均为 37,339,680 B，file bytes=37,339,866；XYZ finite=2,333,730，RGB nonblack=2,333,730；全文件 SHA256 `5a20f63ebee950718d3ab7bbf32905074c3bf793a12d332d6f96fe7b70d24f7c`。
- **测试/构建记录**：本 R3 未亲自执行二进制；查阅最新 `LastTest.log` 与 gtest XML，C 为 **13/13**、D `test_split_types`＋`test_depth_service` 为 **2/2**、C-only Release exporter 为 **3/3**，时间戳晚于相关测试源码，`test_lio_reset_export` 输出 `failures=0`。`final_remediation_diff_check.txt` 为空，ldd 记录未见 undefined symbol/not found。

### 已知非阻断限制

- 57final 没有本次 `/proc/<pid>/exe` 权威核验；事后磁盘 ELF 与 manifest 默认 overlay 哈希不得冒充本次运行时进程哈希。A/B 两组实际 LIO 二进制同样未证实，也不能声称与 52full/57final 完全同版本；旧 A/B 不等同 R2 后的 57final exporter。
- `vfa_final` 是 **Release C-only 隔离构建**，不是原工作区全方案构建。`run_summary.json` 的 C tracking=0 是不解析当前 `[cmf]` 格式的已知缺陷，跟踪结论来自独立重算及 `tracking_continuity.json`。
- 3 次 queue-drop、R1 后代码变化未全部由旧 A/B 重放覆盖等边界继续保留；`CALIGN_metric56final` 仍是无效诊断 run。
- 无真值，**不得声称 ATE、绝对精度或精度提升**；before/after 残差仅为通过门控后的非配对统计。PCD 容量仅指 header 声明点数×point_step，不是传感器或体素理论上限。
