# FL2 LIO + A 与 FL2 VIO 差距分析 - Independent Review

## Review R1

- **Result**: `pass`（仅限本轮“实验与差距分析”范围，不代表 A 重投影改进已实现或 VIO 精度已排名）
- **Scope**: 独立只读核对 `results.md`、`summary.json`、A2/A3/V1 配对 JSON 和 A exporter 关键路径；未启动 ROS/bag，未修改文件。

### Checkpoint Results

- CP-R1（AC-1，当前基线与运行记录）：`pass`。A0–A3 与 V0/V1 均有 manifest、节点日志、TUM 和 LioFrame；VIO 覆盖不足已明确标 degraded，未伪装为健康原生 VIO 基线。
- CP-R2（AC-2/AC-3，机制漏斗与单变量消融）：`pass`。A0 曝光位姿失败、A1 有约束但零接受、A2 assist=0 后出因子、A3 info×100 后放大 dx 的链条有原始日志/CSV；A1 其他前置门控占比标 not_available。
- CP-R3（AC-4，同观测配对）：`pass`。A2 297,092、A3 718,268、V1 32,136 条共同观测与 UV/LOV 数字经独立抽查一致；不同 scan 覆盖未作绝对 LOV 横比，V1 仅代表 15 个稀疏 scan。
- CP-U1（AC-5，解释与改进路线）：`pass`；score **4/5**。时基、门控、6D 先验收缩和观测模型四层区分清楚，建议包含最小验证与停止条件。扣分原因：缺少健康全窗 VIO 基线和逐帧 gate 分类，不能作绝对精度结论。
- CP-R4（AC-6，边界与回归）：`pass`。Python 14/14、VFA 1/1、split types/depth 通过；FL2 SIGINT -11、并发源码变更、运行时 overlay 与最终 source 差异均已披露，未修改 A/FL2/Super-LIO 算法或消息。

### Findings

- 未发现需要返工的数字不一致或坐标口径错误。
- **Advisory**：报告建议的 `pose_history_max_gap` 纯因子接线和 A 重投影因子发布尚未实现；它们是下一阶段实现项，不是本轮遗漏的已承诺交付。实施时需另行授权、构建和回归。
- **Advisory**：V1 的 VIO 负收益只适用于当前稀疏、长插值和低覆盖样本，不能外推到健康 FL2 VIO 或原生单体 VIO。

## Review History

### Review R1
- **Result**: `pass`
- **Evidence**: 上述独立只读抽查与 `results.md`、`summary.json`、三份配对 JSON、原始 factor debug；无 actionable finding。

## Review R2（阶段二，2026-12-09）

- **Result**: `fail`
- **Scope**: 全新只读上下文核对 AC-7–AC-11、Task 7–12、原始 CSV/JSON、A/VFA/D 调用链；未启动 ROS/bag，未修改运行结果。

### Checkpoint Results

- CP-R7（AC-7，时基/诊断）：`pass`。32 列诊断、扁平参数实际生效、等待队列和真实位姿/拒绝记录可追溯。
- CP-R8（AC-8，重投影消息语义与默认回归）：`fail`。坐标、stamp、source、默认 pose6d 和测试通过，但 `factor.lio_sequence=snapshot.sequence` 将 A 快照序号误作 LIO frame sequence；dump 同列也有语义混用。
- CP-R9（AC-9，在线证据与配对）：`pass`；rubric **4/5**。R04/R05/R07 与颜色统计经独立重算一致；限制为 0.20 s 接受数少、跨 run 覆盖不同，结论仅适用短窗/degraded 条件。
- CP-R10（AC-10，深度/地图停止决策）：`pass`。未发现可安全修改的确定性缺陷，未无界扫参；未统计的 depth 字段未伪造为 0。
- CP-R11（AC-11，回归/隔离/交付）：`fail`。测试与隔离证据基本齐全，但 R2 actionable 尚未修复，且最终 source/ELF 对应关系需在 D 字段修复后重新冻结；Task 12 不能完成。

### Findings

- **A2-R2-1（actionable，medium）**：`a_pipeline_factor_exporter.cpp` reprojection 分支及 dump 的 `lio_sequence` 使用 A `snapshot.sequence`。应改为 `latest_frame_sequence_`，另保留独立 `a_snapshot_sequence`（如需要），并加非对齐序号映射测试。该问题不影响当前投影/H/b/LOV，但破坏审计与后续按 LIO sequence 关联。因用户要求不改 D，已转 Task 9 blocked 和 D 协调第 7 节。
- **A2-R2-2（actionable，文档）**：R03 配置 `use_source_image_pose=true`，但 6D 实际走 host `pose_source=1`；已在 `stage2_results.md` 和 Task 10 更正，严格同 host 对照引用 R05/R06。
- **A2-R2-3（actionable，验收证据）**：TR-8.3 原文要求同输入前后比较；现以诊断代码位于 build/decision 之后的只读调用链关闭，并明确未做逐位 CSV 对照。审查接受其作为“静态只读等价论证”的偏差记录；若后续要求严格逐位证据，需补同输入 A/B。
- **Advisory**：`a05047…` 仅为 R00b 时 ELF hash，不能暗示 R01–R08 与当前 D 工作树完全同源；已在结果文档限定。

### Review History

#### Review R2
- **Result**: `fail`
- **Evidence**: 审查者独立重算 R05/R07 等计数、LOV、CI、改善/恶化 scan，均与实现者汇总一致；唯一代码 actionable 为 `lio_sequence` 字段。修复并重新构建后需 fresh Review R3。

## Review R3（阶段二修复复审，2026-12-09）

- **Result**: `pass`
- **Scope**: 全新只读审查者复核 R2 三项 action、`factorFromA()`、exporter/dump、映射测试、结果文档和 hash 清单；直接运行 `test_visual_adapters` 并执行 `sha256sum -c source/vfa_build_sha256.txt`。

### Checkpoint Results

- CP-R7 / AC-7：`pass`。接受诊断位于 build/decision 之后、仅只读序列化的静态等价论证；未强制补逐位 A/B。
- CP-R8 / AC-8：`pass`。A/LIO/publication sequence 已分离，消息使用 `latest_frame_sequence_`；dump 前 68 列兼容，A snapshot seq 位于第 69 列；曝光/header/host 时间戳未引入新错误。
- CP-R9 / AC-9：`pass`，rubric **4/5**。保留短窗、稀疏和 2 s/0.20 s 时效限制，不作实时、全量或 VIO 等价宣称。
- CP-R10 / AC-10：`pass`。停止无依据扫参的结论成立。
- CP-R11 / AC-11：`pass`。VFA 2/2，hash 5/5 OK，R2 action 全部闭环；R09 空因子未被充作在线字段证据。

### Findings

- 无 actionable finding。
- 保留 advisory：R01–R08 的 D 节点 ELF 未逐一冻结；`a05047…` 已明确仅为 R00b hash。最终结论依赖记录的运行日志与 CSV，不声称与当前所有 D 源码逐位同源。

### Review History

#### Review R3
- **Result**: `pass`
- **Evidence**: 上述独立源码检查、测试执行和 hash 校验；阶段二可结束。

## Review R4（阶段三，2026-12-10）

- **Result**: `fail`
- **Scope**: 全新只读 Reviewer 独立核对 AC-12–AC-17、Task 13–18、C++ 时序/数学、A↔宿主 stamp 关联、原始 CSV/JSON、颜色配对、点元数据和 hash；直接运行 6 个 C++ 测试及 Python 自检，未启动 ROS/bag，未修改文件。

### Checkpoint Results

- CP-R12 / AC-12：`pass`。六类信息、T_wi/T_wl、前后验、协方差和 VIO 进程私有量边界清楚。
- CP-R13 / AC-13：`pass`。传播缓冲、非单位 T_il、乱序/陈旧/缺失测试与 R11/R12 在线 A/B 证据成立。
- CP-R14 / AC-14：`fail`（仅 R17 汇总）；R15 数值链和 full-state evaluate/inject 证据 `pass`。pose6d 的 raw acc H/b=0 被误当有效宿主 H/b，应改用真实 `H_host_norm/b_host_norm` 或将 raw 标为 N/A。
- CP-R15 / AC-15：`fail`（TR-16.2 证据完整性）。点同序/元数据核验和“不凭外点绝对数改深度”的停止结论可接受，但缺少明确要求的 anchor 年龄及分来源候选/一致性拒绝计数，不能将该 TR 标为完全通过。
- CP-R16 / AC-16：`pass`；rubric **4/5**。同窗口 pre/post、精确键、block5 CI、覆盖差异和 proxy/native 限制完整，无跨 run 绝对 LOV 排名。
- CP-R17 / AC-17、Task 13：`pass`。10/10 测试、最终 hash 和允许范围核查通过；D 通用文件 hash 校验未发现本轮越界。Task 18 需待 actionable 修复后复审。
- 视觉更新与在线有效性：`pass`。最终 `apply()` 保留 enable/gate/min_constraints/max_dx；pipeline 在调用前也拦截少约束。R15/R16/R17 accepted 最小 blocks=8/9/9，实际阈值 8，中间漏 guard 未改变接受结果，无需作废或重跑在线。

### Findings

- **A3-R4-1（actionable，P2）**：`analyze_stage3.py` 映射 `H_norm/b_norm`，而 D 对 pose6d 将未计算的 raw acc 量写 0、将真实宿主量写入 `H_host_norm/b_host_norm`。影响 R17 数字链/最终 JSON，不影响注入、dx 或 LOV。修复：按字段语义选择 host H/b，raw acc 对 pose6d 为 null，并加“pose6d raw=0、host 非零”的合成回归，重新生成离线结果。
- **A3-R4-2（actionable，P2）**：Task 16/TR-16.2 要求真实 anchor 帧号/年龄和分来源候选、深度一致性拒绝计数；当前只保存 `DepthSource/frame` 于内部结构，CSV 未导出年龄，也没有完整的分来源候选/一致性计数。修复：局部追加诊断列与合成测试，或由 spec owner 正式批准这些子项为 not available/blocked 并更正完成声明；不得写 0 冒充实测。
- **A3-R4-3（advisory）**：`reinject + IMU source` 跳过既有 pose correction，与“未接受时不跳回原始 LIO”的注释存在组合风险。当前实验组均为 external-pose/export，不是在线失效证据；建议补组合回归或明确 guard 不支持。

### Review History

#### Review R4
- **Result**: `fail`
- **Evidence**: Reviewer 独立重算 R11−R12 等待差、R13 age、R15–R17 accepted/limited/iterations 和 LOV CI、R19 388,890 点同序，均与实现者一致；两项交付/验收证据缺陷需物化为 Task/Issue，修复并更新证据后由 fresh Review R5 复审。

#### Review R5
- **Result**: `fail`
- **Evidence**: I-1 配对数字链与 R15–R17 host H/b 独立重算通过；72 列 schema、旧 48 列前缀、源码/ELF 与 D 通用 hash 均通过。R21 披露基本完整。
- **A3-R5-1（actionable，P2）**：A 内部 `frame_index_` 只是 associate 调用计数，不是可追溯的源图像/LIO 帧身份，也没有 anchor exposure stamp；不能单独满足“真实 anchor 帧号”。需补稳定源帧标识或 anchor→stamp 映射，或取得 spec owner 明确范围豁免并更正声明。
- **A3-R5-2（actionable，P2）**：`stage3_summary.json` 的 R17 顶层 `H_norm/b_norm` 仍汇总 raw 0，未应用 pose6d N/A 规则；需将 raw 汇总置 null/改名并标记状态，或统一为 host 语义后重新生成。
- **A3-R5-3（actionable，P2）**：R21 是额外 A 在线回放，超出 Task 17 的 7 组预算；现有记录没有用户批准或正式偏差豁免。需补明确批准凭证，或记录为流程偏差且不作为精度/验收加分证据。
- **A3-R5-4（advisory）**：`sweep_queries/recent_lookups` 是短路后的实际尝试特征数，不是全部 eligible 特征数，不能直接据此计算来源失败率。
- **Status**: Task 18 继续保持 pending；Task 16/I-2 在 R5-1 闭环前重开。

#### Review R6
- **Result**: `fail`（仅流程授权阻断；技术项通过）
- **A3-R5-1 closed**: `associate` 接收真实 exposure stamp，缓存并导出 anchor stamp/秒龄；内部调用序号不再冒充 LIO/源 sequence。合成 100/101/102 与 1 s 年龄断言通过，最终 CSV 74=48+26。
- **A3-R5-2 / I-3 closed**: R17 32 行 raw H/b 均为 `n=0, median=null, sum=null, status=not_computed_pose6d`；host H/b 中位 603363.6498278179 / 271.4973556423158，summary/final JSON 一致。
- **A3-R5-3 remains open**: R21 超预算已有诚实披露，但 Task 17 明确要求用户确认；审查者不能代替 spec owner/user 批准。需用户明确追认 R21 这次额外诊断回放及预算偏差，并同意其不进入精度对照。
- **Non-blocking**: I-2 技术上可 completed；报告残留“72 列”应改 74（已修正）；R21 是 70 列中间版本，最终 stamp/age 字段仅有合成/schema 证据，不能宣称最终 74 列已在线实测。
- **Verification**: Python 分析与 schema 测试通过；final_core hashes 15/15、D generic 5/5；未发现 NaN/Infinity 冒充 null。
