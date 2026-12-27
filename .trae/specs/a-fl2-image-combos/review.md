# A 图像链路与 Super-LIO / FL2 LIO 组合 - Independent Review

## Review R1

- **Result**: `fail`
- **Scope**: 只读检查 spec/tasks、A 与桥源码、运行脚本、`runs_final` 原始日志；未重新构建或启动实验。
- **Evidence**: 审查者独立核对 AC1–AC6，并抽查 Super-LIO/FL2 trace、VIO 消费端与 manifest。

### Checkpoint Results

- CP-R1（AC-1，构建/隔离）：`blocked`。普通与组合构建有通过证据，代码依赖边界未见异常；但 D `ws_src` 整个目录未被 Git 跟踪，`git diff` 为空及 manifest status 哈希均不能证明修改前基线。只能确认本轮未主动编辑 D，不能用 Git 独立证明“未修改”。
- CP-R2（AC-2，四组数据匹配与收尾）：`fail`。真实图像/位姿/点云与有效约束已发生；但 manifest 未保存各节点真实退出码，且 FL2 LIO-only、A image 和桥接组在 SIGINT 后出现段错误，不能声称全部正常收尾。
- CP-R3（AC-3，因子几何/schema）：`pass`。合成投影测试、id/depth 配对、共享 sequence 与真实非零观测有证据。
- CP-R4（AC-4，Super-LIO 回注）：`pass`（短窗冒烟范围）。no-inject applied=0；inject 组 applied=136，同时保留 rejected=43、stale=3、duplicate=5。
- CP-R5（AC-5，FL2 桥安全接线）：`pass`（接线/计数范围）。`final_bridge_imagetime` applied=10；`final_bridge_vio` frames_out=14、applied=13、rejected=0、late=0，未修改 VIO processed=6。processed 不是修正应用数，也不证明视觉收益。
- CP-U1（AC-6，可解释性）：`fail`；score 3/5。原始证据充分，但 results/README 仍引用旧目录并保留“真实 applied 尚未取得”的过时结论，输出目录防覆盖与退出证据不足。
- CP-R6（AC-1/FR-7，运行隔离）：`fail`。domain 上限、setsid 进程组和禁止全局 pkill 已满足；但显式 `OUT` 指向已有目录时会截断旧文件，不满足“不覆盖旧结果”。

## Findings

- **I-R1-1**：`actionable`，中。`run_combo_group.sh` 使用 `mkdir -p "$OUT"`，显式 OUT 可复用并覆盖 manifest/log/trace。修复为父目录可创建、最终 OUT 必须原子新建。
- **I-R1-2**：`actionable`，中。`play_exit_or_timeout=recorded_by_timeout_wrapper` 不是各节点退出码。为 LIO/VIO/A/桥/录制器保存 PID 对应退出状态，区分 SIGINT、139 与 137。
- **I-R1-3**：`actionable`，中。FL2 `final_none/lio.log:14264`、`final_a_noinject/lio.log:1531`、`final_bridge_vio/lio.log:1886` 出现 SIGINT 后 `[ros2run]: Segmentation fault`。LIO-only 也有，不能归因于桥；需排查是否为脚本对 `ros2 run` 包装进程和子进程同时发信号，并如实记录剩余 D 关闭缺陷。
- **I-R1-4**：`actionable`，低。更新 results/README 到 `runs_final`，写入 FL2 applied=10/13、VIO processed=6 和拒绝/未匹配计数；明确无精度、重影、19D 等价或全状态正确性结论。
- **Advisory**：未见单位阵兜底、错误 body_frame、m/6D sequence 碰撞或桥开启时的循环等待；domain 与进程组约束通过静态检查。

## Review History

### Review R1
- **Result**: `fail`
- **Evidence**: 上述 CP-R1/R2/U1/R6 与四项 actionable findings。
- **Route**: 返回 Implement，建立 I-1 至 I-4；D 修改前基线缺失作为独立证据限制保留，不能伪造 Git 证明。

## Review R2

- **Result**: `fail`（仅 AC-2 收尾明确失败，AC-1 证据 blocked；其余 A 侧功能/记录通过）
- **Scope**: 新的只读审查者核对 R1 修复、当前脚本、最终 manifest 与原始计数；未运行构建或实验。

### Checkpoint Results

- AC-1：仍 `blocked`。普通/组合构建与链接边界通过，但 D 基线不可证。mtime 只能作为线索，不能归因具体写入者。
- AC-2：数据匹配通过，但完整收尾 `fail`。FL2 SIGINT 段错误仍存在；历史主矩阵没有逐进程退出码。
- AC-3：`pass`（短窗与合成测试范围）。
- AC-4：`pass`（冒烟范围），applied=136、rejected=43、stale=3、duplicate=5；no-inject=0。
- AC-5：`pass`（接线/单测范围），imagetime applied=10；VIO applied=13、processed=6。
- AC-6：`pass`，4/5，但要求先修正三处记录勘误。
- I-1：可关闭。I-2：当前代码机制可认可，但不能声称历史每组都有退出码。I-4：勘误后可关闭。I-3：作为“A 侧 triage、非桥引入”可关闭，但 AC-2 的 D 段错误仍未解决。

### R2 Findings

1. `actionable`（记录）：results 将 A empty=1 与桥 empty=2 混用。已分别标明。
2. `actionable`（口径）：早期 FL2 A-only 未使用后来新增的显式 `image_time`。已限定为后续 imagetime/bridge 组及当前默认脚本。
3. `actionable`（退出证据）：245 不能写成 128+11；旧 `shutdown_recheck` 的 `exit=...;final_exit=...` 来自上一版脚本，不能验证当前最终回收逻辑。已勘误，并补跑当前脚本的 Super-LIO `exit_recheck` 与 FL2 `exit_recheck_final`。

### 用户决定（2026-12-06）

- FL2 关闭段错误：选择“只记录，不修 D”。
- D 基线：选择“接受本轮未编辑 D 的操作声明与证据限制”。
- 该决定允许按限制交付，但**不等同于修改或豁免原 AC-1/AC-2，也不宣称全部验收通过**。

## Review History

### Review R2
- **Result**: `fail`
- **Evidence**: 上述三项记录勘误、AC-2 未解决和 AC-1 blocked。
- **Route**: 勘误与当前脚本复测已完成；剩余两项受用户选择的范围/证据限制，Task 7 记录 blocked，等待未来基线或正式验收口径变更/ D 修复授权。
