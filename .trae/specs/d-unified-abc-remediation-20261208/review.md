# D 统一整改：独立只读复审与最终状态

日期：2026-12-09  
范围：本任务相关脚本、A/C 修改、测试、manifest、轨迹和统计结论。工作树同时含其他 agent 改动，不能把全部 diff 归为本任务。

## 1. 已执行验证

- 现有独立 workspace 测试：D split 4/4、VFA 2/2、Super 桥 2/2 通过；日志在 `/home/ywj/slam_data/output/d_unified_abc_20261208/final_test_logs/`。
- `trajectory_accuracy.py` 自测通过：SE3/Sim3 scale、非单位 `R_il/t_il` 原点往返、短重叠拒绝、RPE（含 Sim3 scale）。
- 相关已跟踪文件 `git diff --check` 通过；新增 Python 文件通过 `py_compile`。
- A：离线真实 dump 与真实 evaluate-only/注入回归完成，见 Task 7。
- C：retry/depth 单元测试和短程运行对账完成；未做 TSan 与真实慢发布/reset 并发。
- 重复实验：D LIO 5 次有效、D+B 3 次、native LIO 3 次、native VIO 3 次；14 个候选逐流覆盖审计通过。
- 故障/隔离：占用 domain 拒绝、进程组归属、SIGINT/SIGTERM、BEST_EFFORT/RELIABLE 录制、recorder SIGKILL、LIO SIGSTOP、外部 factor+frame 进程污染、缺失流 `NO_FIRST`、dry-run 一致性、子目录录制与运行 ELF 哈希均有证据。

## 2. Review findings 与处置

### 第一轮（6 major / 2 minor）

1. bag 非零退出可能仍 VALID：已增加 `BAG_PLAY_EXIT_*`、完整窗口非零即 `PLAYBACK_ERROR`；部分窗口 `timeout=124` 也必须带 review reason 并降为 `DEGRADED`，不得干净 VALID。
2. 单路停更被其他轨迹行数掩盖：改为按 `record_targets` 逐流行数/last-change watchdog；缺失流独立报 `NO_FIRST:<file>`。
3. 自定义录制路径漏审计：manifest 保存 `record_targets`，health、sorted TUM、metadata 均使用实际绝对路径；重名/重复路径拒绝。
4. 未排序/重复 TUM：精度读取和 runner health 均稳定排序、同 stamp 保留最后值，允许合法零/负时间；空/短输入统一 `REJECTED`/2。
5. Sim3 RPE 未乘 scale：`relative_errors(..., reference_scale=s)` 已修正并加入已知尺度自测。SE3 结果不受该项影响。
6. 运行 ELF 未对账：启动与停止前采样 `/proc/<pid>/exe`，同路径全部哈希必须匹配；区分 `VERIFIED/MISMATCH/NOT_OBSERVED_BEFORE_STOP`。
7. 停止对 SIGSTOP/leader 已退出处理不足：所有记录 PGID 先 SIGCONT，再 SIGINT/SIGTERM/KILL；不只检查 leader 是否存活。
8. 零时间过滤和加载异常：已修复并验证。

### 第二轮（2 major / 3 medium）

1. 晚启动流可能 VALID：同一最早首帧作为窗口起点，`late_start_s>2s` 记 `LATE_START_OVER_2S` 并 `INCOMPLETE`。
2. 播放墙钟超时可能 VALID：新增 `playback_aborted`，在 RUNNING 判定分支内直接 `DEGRADED`，最终退出类 `BAG_PLAYBACK_NONZERO`。
3. ELF 任一匹配即 VERIFIED：改为同路径所有采样一致；处理 `(deleted)` 后缀。
4. health 按文件首尾行而非排序时间：改为排序去重后计算 first/last/duration/gap，并使用 `min(first_stamps)`。
5. 最终状态可能与 exit_class 矛盾：exit_class 移到 metadata/coverage/ELF 最终更新之后，补 `RECORDING_FAILED/CONTAMINATED/INCOMPLETE/RUNNER_ERROR` 等映射。

第三轮确认上述第二项条件位置问题后，已将 `playback_aborted` 直接在 RUNNING 分支降级并通过语法检查。

## 3. 精度结论边界

固定共同窗口 `946685439.099652–946685572.699341` s、SE3、无尺度、最近匹配 ≤0.03 s：

| 配置 | n | 平移 ATE RMSE 均值±标准差 | 姿态 RMSE 均值±标准差 |
|---|---:|---:|---:|
| D LIO | 5 | 3.82±0.93 cm | 0.314±0.106° |
| D+B | 3 | 3.47±0.08 cm | 0.371±0.117° |
| native LIO | 3 | 3.43±0.38 cm | 0.396±0.131° |
| native VIO `/vio/odom_lidar` | 3 | 1.28±0.05 cm | 0.501±0.102° |

这些数值是相对官方 FL2 轨迹的一致性指标，**不是独立真值 ATE**。D+B−D LIO 的 −0.35 cm 小于 D LIO 自身波动，不能宣称 B 带来精度提升。native VIO 与 D+B 的差距含模型、视觉地图、状态耦合、有效帧/覆盖和运行/QoS 差异，不能全部归因于单一模块。

## 4. 未满足项 / 不得宣称完成

- **AC-9/Task 12 独立真值缺失**：本地 bag 无真值，公开论文将 Retail Street 放在自采私有数据部分，未找到公开独立轨迹。需要用户提供外部定位/控制点，或明确接受相对参考作为最终验收。
- **Task 6/AC-4 未达到根因/backtrace 门槛**：当前 D/native 完整 LIO 未复现旧约 40 s 停更或 SEGV，但没有当前二进制的线程栈或 SIGINT 后 gdb backtrace。旧 gdb 日志属于不同二进制/节点，不能替代。
- **C 并发证明不完整**：未做 TSan 和真实慢 publish/trace + reset 并发。
- **Task 5/AC-8 字段不完整**：旧 run 的 raw image header、独立 exposure、applied-wall 覆盖为 0；relay 帧率/最近发布时间未形成机器可读心跳；scan sequence 仅部分 join。
- **Task 10/TR-10.2 未闭环**：缺少同输入、同 blocks 的修复前/后 B decisions/weights 对照。A/C 也未做全量精度重复。
- **话题级污染归属不完整**：已验证“新外部 ROS 进程”检测，但未自动证明每个唯一 frame/factor/image-time 端点的发布者归属。
- 未 stage/commit/push，未回滚其他 agent 修改，未全局清理进程或 `/dev/shm`。

## 5. 主要证据入口

- `/home/ywj/slam_data/output/d_unified_abc_20261208/final_test_logs/`
- `/home/ywj/slam_data/output/d_unified_abc_20261208/crosscheck_v2/common_window/summary.json`
- `/home/ywj/slam_data/output/d_unified_abc_20261208/crosscheck_v2/gap_decomposition.json`
- `/home/ywj/slam_data/output/d_unified_abc_20261208/repeats/`
- `/home/ywj/slam_data/output/d_unified_abc_20261208/factor_audit/unified_factors.csv`
- `/home/ywj/slam_data/output/d_unified_abc_20261208/accuracy/ground_truth_audit.json`
- `/home/ywj/slam_data/output/d_unified_abc_20261208/fault_probes/`
