# D 协调问题修复与验证 - 需求规格

## Overview
- **Summary**: 处理 parity R2、B/LIO 实验交接和 A 阶段三协调清单中仍未闭合的代码与测试项。
- **Purpose**: 让 D 方案的正常实验、严格输出 parity、故障 fail-closed、PCD 产物和诊断字段可被其他 agent 独立复核。
- **Target Users**: 负责 FL2 parity、A/B/C 因子实验和 Retail 全量回放的开发者。

## Goals
- 保持现有状态、协方差、odom 的逐位 parity，不调整 LIO/VIO/Guard/外参/噪声参数。
- 修复原生与 split 输出图像混用，完成图像和点云语义比较。
- 让 RPC 非有限/乱序/超时/退出和 direct 处理停滞明确失败，不产生虚假成功。
- 为 B 实验闭环 PCD、覆盖率、权重来源和序列 profile。
- 补齐 A 所需的接收墙钟、raw H/b 可用性、plane residual 语义等诊断。
- 将 VIO 图像实际足迹越界守卫变成经过回归的明确边界策略。
- 实现有界水位 direct replay，为全量 Retail 提供不依赖全量内存预载的路径。

## Non-Goals
- 不用轨迹、PCD 点数、残差下降或 VALID 推断精度提升；本轮没有新增真值 ATE 结论。
- 不修改 A/B/C 主算法、因子符号、外参、噪声、Guard 或默认视觉权重。
- 不清理、回滚或提交其他并行任务的未提交改动；除非用户再次明确要求，不 commit/push。
- 不用无状态 bag 分段冒充连续全量 parity。

## Background & Context
- 8 秒和 25 秒状态/LIO 对照已通过；全量在 MP=1 + 实验足迹守卫下通过。
- D-1/D-2 的 codec 有限性、长度和 sequence 基础校验已有修复及部分负例，本轮只补端到端和回归。
- 当前仍确认存在：`img_cp` 同时用于染色、`d_native_parity` 默认漏录 vio odom、PCD/manifest 未闭环、B 覆盖率审计缺失、A 诊断字段不完整、direct stall 分支不可达、全量预载无界。
- 用户已拍板：输出要求严格对齐；全量采用有界水位慢放，不采用检查点分段。

## Functional Requirements
- **FR-1**: parity 协议在任何副作用前拒绝错误 schema、长度、非有限值和非法 sequence；响应错误、迟到、重复和超时均使 run 非 VALID。
- **FR-2**: VIO 分别回传染色用 `img_rgb` 与跟踪发布用 `img_cp`；LIO 在原生对应位置恢复，图像、点云 x/y/z/rgb 和 odom 可逐消息比较。
- **FR-3**: parity 默认记录 `/vio/odom_lidar`；视觉地图提供默认关闭、确定性排序的对象/标量摘要。
- **FR-4**: direct replay 按已处理 bag index 有界释放输入；独立进度看门狗记录最后 sequence/index/等待原因，超时明确标记 stalled 并终止本 run。
- **FR-5**: B 模式提供显式 PCD launch 参数、退出保存等待、PCD 头校验和 manifest 审计；缺失/超时不得记为成功。
- **FR-6**: runner 自动收集 B 残差、factor debug、factor trace 的路径/行数/SHA256 与覆盖率、残差和 huber 统计，支持可选最低覆盖率门槛。
- **FR-7**: 提供 per-sequence profile，启动前校验 bag、时钟偏移、相机/外参/FL2/B 参数，并在 manifest 记录路径和哈希。
- **FR-8**: 因子 CSV 明确 `acc_available`、接收墙钟、H/b 语义、权重来源和 proposed/applied 命名；新增列只追加，不改变旧列顺序。
- **FR-9**: 未填充的 `plane_residual_var` 按消息契约写负值；补充点协方差语义说明和可验证样例。
- **FR-10**: VIO 对每点实际 pyramid/search level 的全部当前帧插值和梯度地址做边界检查；非法点显式跳过且不污染正常点，保留计数。
- **FR-11**: 改善 SIGINT 关闭顺序和本地 FL2 日志目录/告警，不掩盖节点崩溃退出码。

## Non-Functional Requirements
- **NFR-1**: 正常路径默认行为和参数保持不变；新增诊断默认关闭或仅影响实验记录。
- **NFR-2**: 所有失败保留 run 目录、sequence、bag index 和原因；不得覆盖历史 run。
- **NFR-3**: 回放内存上界可配置且可观测，不通过丢帧、跳包或改时间戳降低内存。
- **NFR-4**: 所有结论区分 8 秒、25/34 秒、全量、MP=1/MP=4、实验守卫和最终默认构建。
- **NFR-5**: 代码通过 Release 构建和相关单元测试；运行时测试使用独立输出目录与不冲突 domain。

## Constraints
- **Technical**: ROS 2 Humble、C++17/Eigen/PCL；PowerShell 仅用于调用 WSL，复杂脚本写入持久文件。
- **Dependencies**: 子模块 FL2 与 split 必须使用匹配源码/头文件和一致 Eigen ABI；不得混用旧 install。
- **Scope**: 只修改 D 适配/启动/runner、必要的消息与共享 FL2 parity/边界修复；不触碰无关 A/B/C 算法。
- **Resources**: 不全局 pkill、不清理 `/dev/shm`、不删除他人输出；实验只写指定 parity/审计输出目录。

## Acceptance Criteria

### AC-1: 协议与调度 fail-closed
- **Type**: `rule`
- **Given**: 错误 sequence、NaN/Inf、畸形长度、错误响应、挂起 ack 或停滞处理。
- **When**: 运行对应单元或端到端负例。
- **Then**: 当前 sequence 被记录且 run 非 VALID/BLOCKED，后续输入不得被当作成功处理。
- **Pass Condition**: 每类至少一个可复现负例和报告；正常 8 秒回归仍 694/694 PASS。
- **Evidence**: 单元输出、fault report、validity.json、trace 最后未闭合事件。

### AC-2: 输出与视觉上下文可审计
- **Type**: `rule`
- **Given**: 同一输入的 native/split 输出捕获。
- **When**: 比较图像、点云有效 x/y/z/rgb、vio odom 和视觉摘要。
- **Then**: 两张图像字段不混用；有效输出差异为零或有逐帧首个分歧；vio recorder 默认存在。
- **Pass Condition**: 8 秒输出消息配对通过，padding 单列；视觉摘要顺序确定且重复运行一致。
- **Evidence**: output compare JSON、trace、manifest、摘要报告。

### AC-3: 有界 direct 回放与停滞检测
- **Type**: `rule`
- **Given**: 超过预载水位的 bag 和可控处理阻塞。
- **When**: 运行短窗压力测试及主动 stall。
- **Then**: 已确认处理的消息可释放，输入顺序/数量不变；stall 在配置超时内写 BLOCKED/processing_stalled。
- **Pass Condition**: 水位测试无 OOM、无丢包，stall 报告含最后 sequence/index；全量运行内存指标有记录。
- **Evidence**: 回放 manifest、水位/内存记录、stall 报告、输入哈希。

### AC-4: B PCD 与实验审计闭环
- **Type**: `rule`
- **Given**: 启用 body color 和非零 PCD 点数的 B run。
- **When**: 正常退出、PCD 保存超时或文件缺失。
- **Then**: manifest 记录 PCD 和诊断文件；缺失/超时产生明确原因；覆盖率统计可直接读取。
- **Pass Condition**: 两次短 run 生成可解析 `x y z rgb` PCD；负例正确标记 PCD_MISSING/TIMEOUT；CSV 统计与独立重算一致。
- **Evidence**: PCD 头、SHA256、manifest、两次 run 对比、负例报告。

### AC-5: A 侧诊断契约
- **Type**: `rule`
- **Given**: pose6d 和 reprojection 因子各至少一帧。
- **When**: 导出 factor debug CSV。
- **Then**: pose6d 的 raw H/b 明确为 not computed，接收墙钟存在，新增字段不破坏旧列，plane residual 未知值为负。
- **Pass Condition**: 合成或真实短 run 断言通过；文档说明列语义和协方差含义。
- **Evidence**: CSV 表头/样例、单元测试、字段说明。

### AC-6: VIO 图像足迹安全与确定性
- **Type**: `rule`
- **Given**: 含实际 scale 越界点的 seq584 附近输入。
- **When**: 以最终边界策略重复运行并做 ASan/guard 计数。
- **Then**: 不再发生非法当前帧 tap；正常点结果不变，native-native 与 native-split 重复一致。
- **Pass Condition**: 同 ELF 两次越过 seq584 无分歧；8/25 秒回归通过；非法点计数和构建开关明确。
- **Evidence**: guard/ASan 报告、重复 trace、构建哈希。

### AC-7: 配置与关闭流程可复现
- **Type**: `rubric`
- **Dimension**: 实验可追溯性和运维清晰度
- **Scale**: 1-5
- **Anchors**: 1 = 参数来源不明且关闭崩溃；3 = 能运行但需手工补救；5 = profile/manifest/ELF/退出码完整，SIGINT 可重复正常关闭，日志失败不误导。
- **Pass Threshold**: >= 4
- **Evidence**: profile 校验测试、两次 SIGINT 日志、manifest、README。

## Open Questions
- 无。用户已选择严格输出 parity 和有界水位全量慢放；若全量执行受时间/资源限制，只能标记 blocked，不能降级为“默认通过”。
