# A 图像链路与 Super-LIO / FL2 LIO 组合 - Implementation Plan

## Task 1: 冻结接口基线与 A 选项加载复用
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 记录当前 A `VisualPipeline`、D `LioFrame/VisualFactor`、Super-LIO 桥和 FL2 VIO 的只读接口基线及当前工作区改动。
  - 在 A 内提取/复用参数加载，使独立宿主与 `visual_a_app` 使用相同 KLT、深度、重投影、外参和时间参数；避免复制出两套默认值。
  - 新增组合运行参数：frame/image topic、body/world cloud、factor topic、source、inject、窗口、输出目录和观测导出开关。
- **Acceptance Criteria Addressed**: AC-1, AC-2
- **Test Requirements**:
  - `rule` TR-1.1: 对同一 YAML，独立宿主打印的相机 K、Rcl/Pcl、img offset、KLT/深度/重投影关键值与 app 一致；缺参回退有日志。
  - `rule` TR-1.2: 普通 A 构建不查找/链接 `fast_livo_split_msgs`，组合选项关闭时原有目标和默认配置不变。
- **Notes**: 不修改 D 或 Super-LIO 源码；若提取 app 参数加载会扩大改动，则在 A 内新增独立 loader 并复用现有 `loadVisualOptions` 的可提取部分。

## Task 2: A 逐帧视觉观测快照与 m 维因子
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 在 A pipeline 增加默认空的观测回调/快照，位于深度关联和 `ReprojectionConstraint::build` 之后，保留 feature id、世界点、uv、weight、variance、质量和时间。
  - 确保 world point、T_wl/T_lc、K 与当前帧一一对应；不得从 depth vector 按位置错误配对。
  - 在 A 组合节点中转换为 schema v2 `KIND_REPROJECTION_M`，并提供可选 6D correction 发布；sequence 单调且两类消息可区分。
- **Acceptance Criteria Addressed**: AC-3, AC-4
- **Test Requirements**:
  - `rule` TR-2.1: 合成非单位 T_wl/T_lc 和至少 3 个世界点，导出的 point_w 投影回 uv 的误差 <1e-6 px；id/观测顺序一一对应。
  - `rule` TR-2.2: 无效深度、非有限点、过期位姿和空观测不发布；body_frame 固定为 `lidar`，K/T_bc 与配置一致。
  - `rule` TR-2.3: 真实短窗至少发布 1 个含 >=8 observations 的因子；若门限导致 0 个，保留 rejected 统计并定位原因，不伪造数据。

## Task 3: A 独立 LioFrame 图像宿主
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 新增 `a_lio_image_node`，订阅 `LioFrame`、原始 image 和可选 `/lio/cloud_body_dense`，调用 A pipeline。
  - 从 `state.lidar_pose` 取 T_wl；按 `header/scan_end/image_time` 和配置 offset 明确选择位姿时间；world cloud 与 `msg.points` 转成 A 深度输入。
  - 默认 `runtime.mode=visual-debug`、颜色/PCD/轨迹落盘关闭、`reinject=false`、`eskf_inject=false`，避免独立宿主修改任何 LIO。
  - 增加接收、位姿失败、图像丢弃、深度有效、因子发布和处理耗时统计。
- **Acceptance Criteria Addressed**: AC-2, AC-3
- **Test Requirements**:
  - `rule` TR-3.1: 用合成 `LioFrame` 验证 T_wl/T_wi、时间戳、world/body cloud 转换；错误 frame 和 NaN 被拒绝。
  - `rule` TR-3.2: Retail 短窗分别消费 Super-LIO 和 FL2 帧，至少完成 1 个真实图像帧的 KLT/深度/重投影并输出计数；无“单位矩阵兜底”。
  - `rubric` TR-3.3: 时间/坐标可追溯性；scale 1–5；1=靠猜测且无日志，3=主要口径有日志但边界不全，5=每帧来源、时间、外参和深度来源均可审计；threshold >=4；证据为 manifest 与抽样帧日志。

## Task 4: Super-LIO 分组 launch 与回注测试
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 在 A 内新增 launch/脚本，连接现有 `super_livo_split_bridge`、A 图像宿主、可选 D 因子导出器和轨迹记录；不改 D launch。
  - 支持 `inject=false/true`，设置独立 frame/factor topic、domain、输出目录和 QoS。
  - 先做 LIO-only 与 A image 基线，再做 m 维/6D 因子回注；记录桥 trace。
- **Acceptance Criteria Addressed**: AC-2, AC-4
- **Test Requirements**:
  - `rule` TR-4.1: `inject=false` 时桥 applied=0，Super-LIO 输出不因 A 因子改变；默认 production 路径视觉接受/约束仍为 0。
  - `rule` TR-4.2: `inject=true` 时桥只接受匹配 body_frame、schema 和新鲜度的因子，sequence 不重复；至少 1 次 applied 或有明确可复现拒绝证据。
  - `rule` TR-4.3: 每组独立 PID 清理和输出目录，不杀其他实验进程，不覆盖旧结果。
- **Completion Evidence**:
  - `runs_final/superlio_image-none_inject-false_bridge-false_final_none`、`final_a_noinject`、`final_a_inject` 均完成真实播放、节点统计与 TUM 写盘。
  - no-inject applied=0；inject applied=136、rejected=43、stale=3、duplicate=5；无重复 sequence 注入崩溃。
  - 输出防覆盖与逐进程退出记录在 Review R1 后补齐；进程组只含本轮 PID，无全局 pkill。

## Task 5: A 侧 FL2 修正帧桥
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 新增 `a_fl2_pose_bridge`：缓存原始 FL2 `LioFrame`，接收 A 6D pose delta；按 stamp/sequence 匹配并做时效、坐标系、数值、平移/旋转限幅检查。
  - 对匹配帧计算 `T_wl_out=T_delta*T_wl_in`，由显式 T_il 重算 T_wi；只修改 pose/propagated/odom 位姿字段，保留点云、协方差、速度、bias、gravity、图像时间和 source。
  - 支持 `publish_unmatched=true` 原样转发和 `enabled=false` 直通；无法安全修正时转发原帧并计数，不阻塞 LIO。
- **Acceptance Criteria Addressed**: AC-5
- **Test Requirements**:
  - `rule` TR-5.1: 单元测试覆盖单位/非单位 T_il、非零 T_delta、过期/未来/NaN/错误 body_frame/超限因子；输出字段和不变字段断言通过。
  - `rule` TR-5.2: 对同一真实 FL2 短窗，原始与修正话题均可被未修改 `fl2_vio_node` 消费；修正关闭时消息逐字段一致，开启时仅目标帧位姿按预期变化。
  - **Notes**: 若 A 只产出 m 维因子，则先实现 m 维 H/b 到 6D 小修正的有界求解并明确先验；不得把未验证的 m 维观测直接当作位姿真值。
- **Completion Evidence**:
  - 单测全部通过；Review R1 后又为 A 宿主增加显式 `image_time` 位姿时间源及映射测试。
  - `runs_final/fl2_image-a_inject-false_bridge-true_final_bridge_imagetime`: applied=10、rejected=0、late=0。
  - `runs_final/fl2_image-a_inject-false_bridge-true_final_bridge_vio`: frames_out=14、applied=13、rejected=0、late=0；未修改 VIO processed=6。只证明修正帧接线与消费，不证明精度或完整视觉更新。

## Task 6: 四组矩阵与回注集成运行
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 4, Task 5
- **Description**:
  - 用 Retail 同一短窗依次运行 `superlio/fl2 × image=none/a`，再运行 Super-LIO inject 与 FL2 pose bridge 开/关对照。
  - 保存每组 manifest、节点日志、因子统计、轨迹和必要的同视角渲染；记录实际有效窗口而非假定播放时长。
  - 如 FL2 Retail 配置不兼容，仅在 A launch 中覆盖话题/外参；若缺少必要输入，标记 blocked，不修改 D 或伪造结果。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-4, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-6.1: 四组均有独立 attempt 和退出/收尾记录；至少完成有效首帧和 A 处理帧统计；失败组有具体阻塞证据。
  - `rule` TR-6.2: 回注开关组的轨迹、factor trace 和异常计数完整；LIO/visual TUM 在未回注 production 下保持既有一致性约束。
  - `rubric` TR-6.3: 对比可解释性；scale 1–5；anchors 同 AC-6；threshold >=4；证据为汇总表、manifest 和限制说明。
- **Completion Evidence**:
  - 四组均有独立最终 attempt：Super-LIO `final_none/final_a_noinject`；FL2 `final_none/final_a_noinject`。回注对照另有 Super-LIO `final_a_inject`、FL2 `final_bridge_imagetime/final_bridge_vio`。
  - `results.md` 列出实际配置窗口、真实计数、TUM 行数和限制；各组实际覆盖不同，未将 TUM 行数或播放时长当作严格精度对比。
  - TR-6.1 的“正常退出”未满足：FL2 SIGINT 段错误另立 Issue I-3；该缺陷不取消已完成帧处理证据，但禁止声称干净退出。
  - TR-6.2 的既有 production 证据见 `a-lightweight-debug-cleanup` Task 4：Retail/Bright 同 run 的 lio/visual TUM 共同样本最大位置差均为 0（各 1312/657 条）。本轮没有重新跑该 production 对照，也未把它当作组合窗口的精度证据；本轮回注组的 trace/TUM 已保存。
  - Rubric TR-6.3 自评 4/5：矩阵、manifest、计数、时间/坐标和未验证项齐全；扣分项为缺少严格同有效窗口精度指标，且 D 零修改缺少 Git 基线证明。

## Issue I-1: 输出目录必须原子新建
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 6
- **Discovered By**: Review R1（I-R1-1）
- **Description**:
  - 显式 `OUT` 指向已有目录时，`mkdir -p` 后日志和 trace 会被截断，违反“不覆盖旧结果”。
- **Acceptance Criteria Addressed**: AC-6, AC-1
- **Test Requirements**:
  - `rule` TR-I-1.1: 已存在目录（无论是否为空）被拒绝且原文件内容不变；新目录成功创建。
- **Completion Evidence**:
  - 脚本改为先 `mkdir -p "$(dirname "$OUT")"`，再以 `mkdir "$OUT"` 原子创建；已存在时 rc=3。
  - 对 `/home/ywj/p2_tmp/a_lightweight/out_guard` 复测：拒绝启动，sentinel 内容 `keep` 未改变；后续真实运行均使用新目录。

## Issue I-2: 保存逐进程退出证据
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 6
- **Discovered By**: Review R1（I-R1-2）
- **Description**:
  - manifest 只有固定播放包装文案，未记录 LIO/VIO/A/桥/录制器的真实退出状态。
- **Acceptance Criteria Addressed**: AC-2, AC-6
- **Test Requirements**:
  - `rule` TR-I-2.1: 每组 manifest 保存每个受管进程的角色、PID、结束状态/信号及观察到的 139/段错误；不把 SIGINT 或 SIGKILL 误记为算法成功。
- **Completion Evidence**:
  - `exit_recheck_final/manifest.txt` 直接对应最终脚本：playback wrapper exit=124，time_relay/camera/tum exit=0，fl2_lio exit=245；Super-LIO `exit_recheck` 的 super_lio/tum exit=0。
  - 脚本在 SIGINT 后 collect，再对残留进程组 KILL 并 collect；已回收 PID 不重复 wait，包装器返回码由 `wait` 保存。
  - 历史 `runs_final` 主矩阵没有逐进程退出字段，未回填、未伪造；TR-I-2.1 仅对当前脚本及两个退出复测完整通过，对所有历史组保留范围限制。

## Issue I-3: 区分并记录 FL2 SIGINT 段错误
- **Status**: `completed`
- **Completion Evidence**:
  - `shutdown_recheck` 与当前脚本的 `exit_recheck_final` 均只向真实节点发一次 SIGINT，仍复现段错误；当前 manifest 记录 fl2_lio exit=245。LIO-only 同样发生，排除桥引入与重复进程组信号。
  - `results.md` 第 4 节明确记录为 D 关闭缺陷；未修改 D，不声称干净退出。该项完成的是“区分并记录”，不是修复 D 段错误。
- **Priority**: high
- **Depends On**: Issue I-2
- **Discovered By**: Review R1（I-R1-3）
- **Description**:
  - FL2 LIO-only、A image 和桥接组均在收尾阶段出现 `[ros2run]: Segmentation fault`，需排除脚本对包装进程/子进程重复发信号，并记录无法在 A 内修复的 D 关闭问题。
- **Acceptance Criteria Addressed**: AC-2, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-I-3.1: 用修正后的进程组信号做一次 FL2 LIO-only 短复测，保存退出码；若仍崩溃，results 明确列为 D 关闭缺陷，不得声称干净退出，且不修改 D 源码。

## Issue I-4: 更新最终测试结果与结论边界
- **Status**: `completed`
- **Priority**: low
- **Depends On**: Issue I-2, Issue I-3
- **Discovered By**: Review R1（I-R1-4）
- **Description**:
  - results/README 仍引用旧 `runs` 并称 FL2 applied 未取得，和 `runs_final` 证据冲突。
- **Acceptance Criteria Addressed**: AC-6
- **Test Requirements**:
  - `rubric` TR-I-4.1: 可解释性；scale 1–5；anchors 同 AC-6；threshold >=4；证据为更新后的矩阵、manifest 路径、applied/VIO/processed 区分和未验证项。
- **Completion Evidence**:
  - `results.md` 已更新为 `runs_final` 最终矩阵，明确 FL2 applied=10/13、VIO processed=6、Super-LIO applied=136 及所有主要拒绝计数。
  - README 第 9.2/9.4 节同步 raw-frame 接线、时间源、防覆盖和关闭段错误。
  - Rubric 自评 4/5：满足复现路径与结论边界；扣分于无严格同窗口精度/性能指标、D 基线不可证。

## Task 7: 独立审查、清理与交付
- **Status**: `blocked`
- **Blocked By**: AC-1 所需的 D `ws_src` 修改前基线不存在；AC-2 仍有可复现的 FL2 SIGINT 段错误。用户已选择本轮不修 D，并接受“本轮未编辑 D”的操作声明与证据限制，但未正式豁免原验收条件。
- **Unblock Condition**: 提供可信的 D 任务前哈希/Git 基线；并由用户授权修复 D 关闭问题、正式调整 AC-2 收尾标准，或接受以“已知外部缺陷”结束验收。

### 当前证据与遗留边界（2026-12-06 Review R2 后）
- Task 1–6 已完成各自实现/冒烟证据；I-1/I-2/I-4 已修复或记录范围限制，I-3 的 A 侧 triage 完成但 D 关闭缺陷未修复。
- 普通/组合最终构建与全部单测通过；Super-LIO 退出复测为 exit=0。
- FL2 真实 6D applied 已取得（10 和 13），未修改 VIO processed=6；但 D SIGINT 段错误仍存在，且无 D 修改前 Git 基线。
- 详细数据见同目录 `results.md`，独立审查见 `review.md`。
- **Priority**: medium
- **Depends On**: Task 6
- **Description**:
  - 恢复普通 OpenCV/A 构建，检查默认配置和工作区差异；移除临时调试代码与不属于交付的产物。
  - 由新的只读审查者核对：D 未被修改、坐标/时间方向正确、默认关闭、因子 schema 一致、测试证据真实且结论未夸大。
  - 在 A README 和本 tasks 中记录运行命令、支持矩阵、已知限制和未验证项。
- **Acceptance Criteria Addressed**: AC-1, AC-6
- **Test Requirements**:
  - `rule` TR-7.1: `git diff --check` 通过，普通构建成功，原 visual_a_app 可执行；本任务对 D `ws_src` 无写入。
  - `rule` TR-7.2: 独立 review 的每个 actionable finding 均转为 pending issue 并修复/复测；最终无未处理高优先级问题。
  - `rubric` TR-7.3: 交付可复现性；scale 1–5；anchors 同 AC-6；threshold >=4。
- **Completion Evidence**:
  - `FINAL_VERIFY_OK`: 普通/组合构建成功；`test_factor_snapshot`、`test_fl2_pose_bridge`、`test_lio_image_mapping` 全通过；脚本/Python 语法及 `git diff --check` 通过。
  - R1 的 I-1/I-2/I-4 已修复并复测；R2 指出的 empty 归属、早期 FL2 时间口径和 245 退出码释义已勘误；I-3 的 triage 已完成，但 AC-2 的“干净收尾”仍因 D 段错误未通过。
  - TR-7.1 中“本任务对 D 无写入”只有执行者操作记录和时间戳旁证，缺少任务前哈希/Git 基线，不能独立证明；因此该项保持未完全通过，AC-1 的 Git 证据为 blocked。
  - Rubric TR-7.3 自评 4/5：命令、参数 SHA、manifest、原始日志和限制均可定位；历史早期 attempt 的退出码未回填，D 基线与严格精度对比缺失。
