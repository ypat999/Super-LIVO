# FL2 拆分↔原生 parity：R2 复核结论与需 D 统一处理的问题

> 复核时间：2026-12-09 17:35–18:05。
> 本会话严格只读 `solution_d_fastlivo2/**` 与 `third_party/FAST-LIVO2-ROS2`，**未修改 D 源码、未提交/回退**；只新增/修改了 parity 输出目录中的独立脚本、探针、比较器，以及本 spec 的 `tasks.md`。
> 所有新证据在 `/home/ywj/slam_data/output/d_unified_abc_20261208/parity/r2_20261209/` 和 `parity/runs/r2*`。

## 1. 当前已通过、无需 D 返工的部分

基线：FL2 当前 HEAD `78a7fa1c80e6e6f0c53b726261923950b2cb7477`（父 `248c35c`，含 D 的 parity trace/同步 hook），`ws_generic` 头文件与源码一致、`liblaser_mapping.a`/`fastlivo_mapping` 新于对应源码；split 在全新 `parity/ws_r2` 独立构建成功，现有 4 个单元测试全过。

| 验证 | 结果 |
|---|---|
| 8 秒纯 LIO：`r2n001` vs `r2d001` | 1802/1802 输入；536/536 事件；pre/post TUM 59/59；post 最大差 0，pre `5.995e-15` |
| 8 秒完整 LIVO 锁步：`r2vn001` vs `r2vd001` | 1802/1802 输入；694/694 事件；pre/post 59/59；post 0，pre `4.330e-15`；含 79 个 VIO 包、59 个 LIO 包和 Guard skip |
| VIO odom：`r2vn001` vs 补录的 `r2vd002` | `/vio/odom_lidar` 58/58，最大差 **0.0** |
| codec 合成往返 TR-5.1 | state 25 + cov 361 + 全部 `pointWithVar` 字段 + 4 节点三层 octree，double 位模式一致；截断树/重复顶层 key 被拒；`ROUNDTRIP_FAILURES=0` |
| 25 秒完整 LIVO：`r2vn025` vs `r2vd025` | 5566/5566 输入；2174/2174 事件；pre/post 187/187；post 0，pre `7.105e-15`；state/propagat 全字段及 361 cov `max_abs_diff=0`、bit-identical ratio=1.0；轨迹约 9 m |
| 同输入重复：`r2d001` vs `r2d002` | 536/536 事件；state/cov 全部 bit-identical；pre/post TUM PASS |

结论：**正常路径在 8 秒与 25 秒窗口均未发现数值分歧，且 8 秒 LIO 同输入可复现**。下面的问题主要是故障验收、地图级证据、输出范围和长窗可扩展性，不是要求重做已有同步链路。

---

## 2. 必须 D 修代码的问题

### D-1（高，TR-5.3 / AC-7）非有限字段可进入 `processFrame`

当前位置（行号以本次复核为准）：

- `solution_d_fastlivo2/ws_src/fast_livo_split/include/fast_livo_split/vio_parity_codec.hpp`
  - `decodeCovariance()` L60–70：只检查 `in.size()==361`，不检查有限性。
  - `decodeState()` L44–49：`s.cov.allFinite()` 在 `decodeCovariance()` **之前**执行，检查的是旧默认 covariance，不能发现请求里的 NaN/Inf。
  - `decodePv()` L125–157：只检查数组长度一致性，不检查 `point_b/point_i/point_w/normal` 和 4 个 3×3 矩阵是否有限。
  - `decodeVoxelNode()` L199–237：不检查 `center/plane_center/plane_normal/plane_d/radius/plane_var/quater_length` 有限；`layer/max_layer` 也未做合理范围/父子层一致性校验。
- `fl2_vio_node.cpp::handleParityRequest()` L266–330：未校验 `rs_omega_b/rs_accel_w` 与 `image_time` 有限。

已复现（不是静态猜测）：独立探针 `r2_20261209/protocol_probe.cpp` 输出

```text
decodeCovariance(nan): ok=1 error='' cov00=nan
decodePv(nan): ok=1 error='' points=1 point_b0=nan
NONFINITE_ACCEPTED_COUNT=2
```

请 D：

1. 在任何 `processFrame` / 地图重建副作用之前，对 state、两个 covariance、全部 PV 浮点字段、RS 量、image_time、体素数值做 `allFinite` 校验。
2. 校验 covariance 维度后再查有限性；可选地检查对称性/正定性，但**不要**擅自重建或“修正”协方差，失败直接 `ok=false`。
3. 错误信息带 `sequence` 和具体字段；LIO client 收到后 fail-closed，不得继续推进并记为等价。
4. 增加负例：NaN/Inf 各至少一个 state、cov、PV、voxel；畸形长度、截断树、错误 schema。

**2026-12-10 复核更新**：当前 D 源码已在 `decodeState/decodeCovariance/decodePv` 及 voxel payload 中加入有限性/范围校验，server 也检查 `image_time/rs_*` 与 state/cov 长度。独立探针重编译后实测 NaN state、NaN cov、NaN PV、短 covariance **4/4 拒绝**，`NONFINITE_OR_MALFORMED_ACCEPTED_COUNT=0`，日志 `parity/r2_20261209/protocol_probe_after_fix.log`；D 的 `test_vio_parity_codec` 此前运行 `PARITY_CODEC_FAILURES=0`。因此 D-1 的 codec 缺口在当前版本已闭合；LIO response 解码也复用了相同校验。仍以运行时故障注入覆盖“错误 response 不得继续推进”，不把 codec 单元结果等同于端到端验收。

### D-2（高，TR-5.3 / TR-6.3）VIO server 不校验请求 sequence

`handleParityRequest()` 只把 `req.sequence` 回填到 response（L268），没有 expected sequence / 重复 / 乱序 / 跳号检查；LIO client 只核对“响应 sequence == 本次请求”。

请 D：

- server 为每个 LIO run/generation 维护期望 sequence（首包与 reset 语义明确），对重复、乱序、跳号、旧 generation 返回 `ok=false` 并记录 trace。
- reset / 新 bag / 节点重连后sequence 如何重新开始要写清楚，避免把合法重启误判为攻击。
- LIO 侧对重复/迟到 response、future 超时、VIO 节点退出继续保持 fail-closed；补对应故障测试（见 D-4）。

**2026-12-10 状态**：当前 `fl2_vio_node.cpp` L278–283 已在任何解码/`processFrame` 副作用前要求 `req.sequence == expected_parity_sequence_ + 1`，并在 L310 解码成功后才推进期望值；LIO 侧 L404–423 核对 `res->sequence == req->sequence`、ok/尺寸/有限性并抛错。已用真实合法首帧实测：seq=1 接受，重复 seq=1、跳号 seq=3 均拒绝且 expected=2（`runs/fault_vio_request_sequence002/tr53_sequence_request_report.json`）。LIO stale response 端到端负例也通过：假服务返回 ok=true 但 response seq=0，LIO 抛 `invalid response sequence=1`，run 非 VALID（`runs/fault_vio_response_stale001/tr63_wrong_sequence_response_report.json`）。future response、重复/迟到 response 与 ack 超时仍需补测，不能仅凭这些结果标记 TR-6.3 全部通过。

### D-3（中，TR-7.1 / AC-5）缺少视觉地图对象级摘要

当前只比较了 LIO 侧 `_pv_list` 和 LIO 体素 octree 的哈希；VIO 进程自己的 `feat_map`、`sub_feat_map`、`visual_submap`、`new_frame_/ref frame`、观测/patch、`grid_num`、`warp_map`、`frame_count` 等没有 sequence 级摘要。8 秒状态逐位一致只能间接说明“该窗口内尚未分叉”，不能证明地图对象等价。

请 D 在 **parity 专用、默认关闭** 的 trace 中输出：

- 每包前后：视觉点 key/数量、每点观测数、`is_converged_`、`has_ref_patch_`、`normal_/previous_normal_`、`pos_`、patch 均值/必要时 patch 内容哈希；
- Frame：`id_`、时间戳、`T_f_w_`、相机模型/图像内容哈希、金字塔层数；
- TD/exposure/frame_count、`td_step_pending`、`img_time_offset`；
- 确定性遍历顺序（先排序 key/id，禁止直接对 unordered_map 迭代顺序做唯一哈希）。

若每包全量 patch 哈希太大，可先输出结构+标量摘要，并允许对首个分歧包导出完整原始对象。

### D-4（中，TR-3.2/3.3、TR-6.3、AC-7）三类故障注入尚未落地

需要 D 提供可控的测试钩子/入口（不要影响正常路径）：

1. **输入背压**：人为暂停/延迟 LIO 处理超过 `direct_stall_timeout`，验证 runner 标记 `PARITY_BLOCKED` 并保留等待中的 sequence，而不是继续出“成功”。
2. **重复/回退图像**：向同一输入流注入重复时间戳、回退时间戳、间隔 <0.02 s 的图像；验证 native 与 split 在同一 sequence 给出相同接受/拒绝原因。现有 `img_cbk`/`imageTimeCbk` 只有 ROS 日志，没有结构化 `accept/reject reason` trace，建议补 parity-only 事件（`duplicate`/`loop_back`/`too_close`/`no_lidar_yet`）。
3. **VIO ack 故障**：延迟/丢弃 ack、重复 response、乱序 response、VIO 进程提前退出；验证当前 run 在对应 sequence `PARITY_FAILED/BLOCKED`，且 LIO 不会独自继续被记为等价。

注：比较器侧“丢 sequence / 改时间戳 / 改 covariance 字节”的合成测试（TR-2.2）已有 7 项基础；上述是**运行时**负例，不能用离线比较器测试替代。

**2026-12-10 TR-3.2 额外代码审查发现**：当前 `LIVMapper::run()` 中 `if (!fed && !parity_direct_eof_)` 的 direct stall 分支不可达。`parityDirectPump()` 在窗口结束/消息耗尽返回 `false` 前已设置 `parity_direct_eof_=true`，而未 EOF 时成功投递会返回 `true`；因此 `direct_stall_timeout` 无法对“sync/handleVIO/RPC 调用本身卡住”计时并写 `BLOCKED`。需要独立于主处理循环的进度看门狗（或等价的可测试阻塞点），记录最后完成的 sequence、最后 bag index 和等待原因，超时写 `BLOCKED/processing_stalled` 并终止本 run；仅靠 runner 的 odom 停滞不能满足“保留正在等待的 sequence 且由 direct 状态明确阻塞”的语义。`fault_vio_ack_hold001` 已实测外部 odom watchdog 在 30 s 后终止卡住的 split run，最后未闭合 `vio_before` 为 seq18，pre/post 均 STALL、validity INCOMPLETE，但这不是上述 direct watchdog 的 PASS。

**2026-12-10 EOF 子项在 native/split 均通过**：共享 `LIVMapper.cpp` 的 direct EOF 分支在仍有 `lidar_pushed` 或 LiDAR 队列时改为 `BLOCKED/unprocessed_lidar_at_eof`。独立 `ws_eoffix` 与 `ws_eoffix_split`（LIO `b1ba042e…`、VIO `51ba83c7…`）均在 IMU-cut sequence 80 停止，accepted/index=972、remaining_lidar=40，runner 非 VALID；split 报告为 `runs/fault_split_imucut_eoffix002/tr32_split_eof_fail_closed_report.json`。同构建正常 8 秒 native-split 694/694 events、状态/cov 最大差 0，pre TUM 最大 `4.3299e-15`、post 0。该修复只关闭“剩余 LiDAR 却 COMPLETE”的 fail-open，**不等于** TR-3.2 的主动暂停/门闸超时，也不等于 TR-6.3 的 ack 超时已通过。另：`fault_split_imucut_eoffix001` 是脚本切换 bag 失效造成的正常 Retail 误配置 run，不得引用为故障证据。

**2026-12-10 ack/旧 response 实测补充**：`fault_vio_ack_hold001` 在第 5 个 RPC 挂起响应，runner 30 s odom watchdog 报 pre/post STALL并终止，validity INCOMPLETE，未产生后续成功轨迹（`runs/fault_vio_ack_hold001/tr63_ack_hold_report.json`）；这不是 LIO 内部 10 分钟 RPC 超时。`fault_vio_response_stale002` 首 RPC 正常、第二 RPC 返回旧 seq=1，LIO 立即抛 `invalid response sequence=2` 且 run 非 VALID（`runs/fault_vio_response_stale002/tr63_wrong_sequence_response_report.json`）。传输层真正的重复/迟到 response（同一合法 response 被投递两次或晚于下一请求到达）及可在短测试中触发的 RPC timeout 参数仍未覆盖。

### D-6（新，输出 parity 真实差异）`parity_native_output` 把 `img_cp` 同时当作 `img_rgb` 染色

**证据（2026-12-10，MP=1 + EOF/footprint 守卫）**：native `r2n_output_capture004` 与 split `r2vd_output_capture004` 均 VALID，trace 694/694 一致；各记录 58 张 `/rgb_img`、117 条 `/cloud_registered`。58/58 图像 payload 完全相同；点云 x/y/z 在所有消息上一致，57 条消息的 `rgb` 字段哈希不同，raw 哈希有 58 条不同。首个非空云 index=1 的 x/y/z/rgb 全部相同，仅 padding 不同；首个 rgb 语义失配为 index=3。报告：`runs/compare_r2n004_vs_r2vd004_output_messages.json`，原始记录为两 run 的 `output_messages.jsonl`。

**代码链**：共享 `vio.cpp` 的 `processFrame()` 同时克隆 `img_rgb` 与 `img_cp`；`plotTrackedPoints()` 在 `img_cp` 上画绿/蓝圆点。原生 `LIVMapper::publish_frame_world()` 用 **`vio_manager->img_rgb`** 给点云染色，而 `publish_img_rgb()` 用 **`img_cp`** 发布图像。D 的 `fl2_vio_node.cpp` 在 `restore_native_output` 时只回传 `vio_->img_cp`；`fl2_lio_node.cpp` 收到后执行 `img_rgb=img_cp=color->image`。因此 LIO 侧确定存在“用带跟踪圆点的图染色”的恢复错误，与“图像/x/y/z 一致、部分 rgb 不同”的现象高度吻合；但本轮尚未直接比较同一帧 `img_rgb/img_cp` 的像素差，也未逐帧比较回传的 `T_f_w_`，故不能宣称该缺陷已解释全部 57 条 rgb 差异，修复后仍需复跑确认是否还有投影/位姿因素。

**建议最小修复**：response 分别携带 `output_img_rgb` 与 `output_img_cp`（或明确一个染色专用字段，保留现有 `output_image` 给图像发布），LIO 侧分别恢复；不要用同一张图代替。schema 注释也应修正：当前 `ProcessVioFrame.srv` 第 57 行把单个 `output_image` 描述为同时用于 coloring/image publishers，与原生实现不符。修复后需重采 native/split，比较有效 x/y/z/rgb 字段；padding 单独列为 raw serialization 差异，不与颜色语义混算。本轮**未修改 D 源码**。

### D-5（低，但影响证据完整性）`d_native_parity` 默认不录 vio.tum

`fl2_experiment.py` 的 `d_native_parity` 默认 recorder 只有 pre/post；`native_vio` 默认有 `/vio/odom_lidar:vio.tum`。本次显式 `--record-topic /vio/odom_lidar:vio.tum` 后已证明 split 正常发布且 58/58 差 0。

请把 `/vio/odom_lidar:vio.tum` 加入 `d_native_parity` 默认 recorders（或在 manifest 明确声明该模式不承诺 vio 输出），避免后续报告把“未录制”误读成“未发布/健康 0”。

### D-6（中，Task 3/9）全量 Retail 的 direct replay 内存上限

`--direct-preload-all` 会把整窗原始消息预载进内存，只适合有限短窗；Task 3 Notes 已写明全量需要分段/水位背压。请 D 在进入 Retail 全量前提供有界水位方案（按已处理 bag index 释放、保留门闸与 stalled 检测），或明确支持“带完整状态检查点的分段执行”。否则 23 GiB WSL 上全量回放有 OOM 风险，且不能用无状态分段冒充连续 parity。

### D-8（高，共享 FL2 / TR-6.2、TR-9.1）VIO 实际金字塔跨步可越界读当前图像，导致 native 运行间非确定

2026-12-09 全量对账发现：native `r2vnfull001` 与 split `fixdfull001` 在 seq584 `vio_after` 首次失配，但同一 ELF 的 native-native 也在同一帧不复现，因此不是 RPC 特有。

已闭环的证据：

- seq584 `vio_before` state/propagat/cov、图像、视觉地图、选点/ref patch、全部 warp patch、曝光均相同。
- 同 ELF `64bfa92e…`、MP=1 的 `allA001`/`allB001`：level3/iter0 共 80 点，排除 i=76 后 79 点的 `clean_z_sha=0295d8bd…`、`clean_h_sha=31d22dac…` 完全相同；只有 i=76 的 z 不同。
- i=76 的 `u=486.212463,v=407.087769`、`search_level=2`，故实际 `scale=1<<(3+2)=32`。`u_i=480,v_i=384`，patch 基点最大可达 `(r=448,c=576)`；梯度/双线性 tap 最大到 `r+2*scale=512`、`c+2*scale=640`，而图像是 512×640。即越过最后合法下标 511/639。
- 根因是入口 `isInFrame(pc.cast<int>(), border)` 的 `border=40` 只按基础 `patch_pyrimid_level=4` 预留，未计入 `search_level`；实际 `scale` 可到 32。
- 证据：`parity/r2_20261209/ANOMALY_full_seq584.md`、`points_allA_vs_allB_seq584.json`、`ekf_oobA_vs_oobB_seq584.json`。

请 D/FL2 维护者统一修复 `updateState()`（以及若启用的 `updateStateInverse()` / `getImagePatch()` 路径）：按每点实际 `level+search_level` 检查 patch 的所有插值与梯度地址，非法点不得继续读取；可跳过该点并清零本轮对应 z/H 行，或采用明确的边界策略，但不得改变正常点权重、噪声、Guard 或曝光参数。修复后需：

1. 同 ELF native-native 至少两次通过 seq584 及 34 s 窗口逐位重复；
2. native-split 重跑 25 s 和全量，确认 seq584 之后不再放大；
3. 用 ASan 或等价 guard 记录修复前后 OOB 计数。

本会话在共享 FL2 工作树中只加了**默认 OFF** 的 `FL2_PARITY_GUARD_VIO_IMAGE_FOOTPRINT` 实验开关和 parity 诊断，尚未设为默认，也未改 `solution_d_fastlivo2/**`。最终修复是否采用“跳过点”及诊断代码去留需用户/D 明确，不要直接把实验开关当成已批准的最终协议。

**2026-12-10 补充（native-split 34 s）**：用同一 `ws_guardfinal` FL2 库独立构建 `ws_guard_split`（`fl2_lio_node=511d3862…`、`fl2_vio_node=85a39590…`，`FAST_LIVO_SPLIT_MP_PROC_NUM=1`），`guardFinalA001` vs `guardSplitA001`：7571/7571 输入、2959/2959 trace 事件、state/propagat/cov 最大差 0，pre TUM 252/252（max `7.883e-15`）、post TUM 252/252（max 0），两侧 VALID/reasons=[]。codec `PARITY_CODEC_FAILURES=0`，split 现有 4 项测试通过。`vio.tum` 因 split 未录制为 MISSING，未计入 PASS。**全量结果（2026-12-10）**：`guardFullN001` vs `guardFullD001` 均 `VALID/reasons=[]/CLEAN_EXIT`，30157/30157 输入、2707 sequence、`remaining_lidar=0`；11850/11850 事件配对，state/propagat 全字段及 361 cov `max_abs_diff=0`、bit-identical ratio=1.0（cov 8,555,700/8,555,700），pre/post TUM 1023/1023（post 0，pre `7.9936e-15`）。证据：`parity/runs/pair_summary_guardFullN001_vs_guardFullD001.json`。注意这是 **MP=1 + 实验守卫/诊断构建**；该次 `vio.tum=MISSING`，但同 ELF 的 `guardFullDVio001` 已显式补录并与 `guardFullN001` 通过 1022/1022、最大差 0 的比较，trace 也再次 11850/11850 PASS（`runs/compare_guardFullN001_vs_guardFullDVio001_trace.json`、`..._tum_vio.json`）。这不是 D-5 默认录制已修复，也不能外推为所有输出/故障项 PASS。默认 MP=4 的同守卫 34 s 重复性已通过：`guardMP4A001`/`guardMP4B001` 均 VALID，2959/2959 events、state/propagat/cov 最大差 0、`first_mismatch=null`，证据 `parity/r2_20261209/compare_guardMP4A_vs_B_trace.json`；默认 MP=4 全量尚未复跑。原 `r2vnfull001` 已确认 VALID/CLEAN_EXIT、30157/30157 输入且 `remaining_lidar=0`，其 seq584 数值失配不因运行完整而消失。

### D-7（流程/基线）最终冻结点需要重新确认

Task 1 原冻结 `248c35c4`，当前 FL2 已是 `78a7fa1`。本次 R2 证据对应 `78a7fa1` + 当前 D（split ELF `41da5e9f…`/`0b86ecf9…`）。请 D 在进入 Task 8/9 前：

- 明确最终冻结 commit/工作树哈希；若再改 `LIVMapper.*`、`vio.*`、codec、消息定义或 runner，请提前告知并避免在回放中途修改；
- native 与 split 同时重建，更新 `baseline.json`/ELF 清单；不要只重编一侧；
- 不要回退本会话在 parity 目录新增的独立探针/报告（它们不影响 D 构建）。

---

## 3. 需要用户/规格层面拍板，不能只靠 D 写代码

### Q-1：是否要求“彩色图 / 彩色点云 / PCD / 完整 VIO 发布上下文”也 parity？

当前 split 在 `parity_vio_client_` 分支**显式跳过** `publish_frame_world()` 和 `publish_img_rgb()`，只清空 `pcl_w_wait_pub` 门闸；response 虽带 `camera_t_f_w`/`camera_id`，但没有回传图像、彩色云或 `new_frame_` 全部发布状态。因此：

- 已证明：状态、协方差、PV、LIO 体素上下文、odom（含 `/vio/odom_lidar`）；
- 未证明：原生彩色图、彩色点云、PCD、完整视觉发布上下文。

请选择：

- **(A)** 本轮 parity 明确限定为“状态/协方差/地图查询/odom”，把图像/PCD 输出列为非目标，相应修改 AC-5/Task 7/Task 9 的措辞；或
- **(B)** 要求输出也严格等价，D 需补传发布上下文或在 VIO 进程完成同源发布，并做逐消息/逐点比较。

在拍板前，不应宣称“完整 LIVO 所有输出等价”。

### Q-2：全量 Retail 是否允许带完整状态检查点的分段？

规格 Open Questions 仍未关闭。若不允许，就必须实现 Q/D-6 的有界水位回放并一次慢放；若允许，需要定义并验证检查点包含 LIO 状态、IMU 缓冲、体素地图、视觉地图、TD/曝光与调度簿记，不能简单切 bag 后重置。

---

## 4. 本会话可继续承担、不需要改 D 的部分

1. 已完成 25 s 完整 LIVO 与 8 s LIO 重复性（见 §1）；更长窗可在 D 确认冻结基线与资源水位后继续，但完整视觉地图对象比较仍受 D-3 限制。
2. 扩充 parity 侧合成测试与报告：比较器对缺失 sequence、时间戳、协方差字节的负例；按 pair 归档报告（已改 `verify_pair.py`，不再覆盖 `compare_final_*`，并支持 `PARITY_MANIFEST`）。
3. 整理现有 run 的输入/状态/地图哈希覆盖表，标出哪些 AC 有直接证据、哪些只有间接证据。
4. 待 D 修复 D-1/D-2 后，重跑独立探针和真实 8 秒/25 秒回归，确认负例被拒且正常路径仍 bit-identical。

## 5. 一键复核入口

```bash
# 当前 D 源码独立构建 + 现有测试（写入 parity/ws_r2，不碰 ws_generic）
bash /home/ywj/slam_data/output/d_unified_abc_20261208/parity/r2_build_verify.sh

# 非有限字段负例（预期复现 accepted=2，D 修复后应变为拒绝）
bash -lc 'source /opt/ros/humble/setup.bash; python3 /home/ywj/slam_data/output/d_unified_abc_20261208/parity/r2_build_probe.py'

# 合成往返
bash -lc 'source /opt/ros/humble/setup.bash; python3 /home/ywj/slam_data/output/d_unified_abc_20261208/parity/r2_build_probe.py /home/ywj/slam_data/output/d_unified_abc_20261208/parity/r2_20261209/codec_roundtrip_probe.cpp'

# 8 秒 LIO / VIO pair（脚本使用新 r2 标签，不覆盖旧 run）
bash /home/ywj/slam_data/output/d_unified_abc_20261208/parity/r2_lio_pair.sh
bash /home/ywj/slam_data/output/d_unified_abc_20261208/parity/r2_vio_pair.sh
```

注意：`r2_vio_pair.sh` 末尾的比较目前只自动比较 pre/post；vio 输出请用 `r2_vio_split_record.sh` 或显式 `--record-topic /vio/odom_lidar:vio.tum` 后比较。
