# 方案 C 分组适配 - 实施计划

## Task 1: 建立 C 专属 split 桥包与依赖边界
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 在 `solution_c_high_precision_vio` 新增 `super_livo_visual_c_split_bridge`，使用 C++17（Super-LIO 专用可执行除外，若确需链接则独立 target 并使用 C++20）。
  - 只依赖 C 算法库、`fast_livo_split_msgs`、`fast_livo_split::fast_livo_split_types`、既有 `super_livo_common`；FL2 库仅由 C 专属 FL2 target 可选链接。
  - 提供 C 与 D 的源码/安装路径解析和明确的 `BUILD_TESTING`；不修改根 CMake、D 共享包或 A/B 文件。
- **Acceptance Criteria Addressed**: AC-1, AC-2
- **Test Requirements**:
  - `rule` TR-1.1: 配置与 Release 构建成功；`ldd`/链接依赖检查证明 C 算法库不依赖 FL2/Super-LIO，新包只含 C 专属 target。
  - `rule` TR-1.2: `git status` 证明没有编辑 `solution_d_fastlivo2/ws_src/visual_factor_adapters`、A/B、Super-LIO 子模块或 FL2 fork。
- **Completion Evidence**:
  - `super_livo_visual_c_split_bridge` Release 构建成功，生成 `c_factor_exporter`、`fl2_c_lio_node`；FL2 target 不链接 `super_livo_visual_c`，C 算法库本身未修改。
  - 最终差异审查待 Task 8 执行；当前未编辑 D 共享 exporter、A/B、Super-LIO 或 FL2 源码。

## Task 2: 实现 C LioFrame/图像/IMU 匹配与因子导出器
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 将现有 C exporter 的必要能力迁移为 C 目录实现，不修改共享旧 exporter；复用 D `fromHostRays`、`interpolatePose` 和消息类型。
  - 订阅可配置 `split.frame_topic`、图像、IMU；维护有界 T_wi 历史，处理时钟重置/乱序/重复。
  - 保留 C 质量、scale/depth 门控、host_stamp、点 ID 和中性未评估质量；输出 `source=c-host-rays`、`body_frame=imu`。
  - 每 5 s 输出 published/rejected/no_history/no_valid_host 等计数，并写可选 sequence trace。
- **Acceptance Criteria Addressed**: AC-2, AC-4
- **Test Requirements**:
  - `rule` TR-2.1: 合成至少 3 组非单位 T_wi/T_ic/host_stamp，验证世界点、像素重投影、ID、时间戳、quality=-1/0 和消息字段；超出历史与过大插值间隔必须拒绝。
  - `rule` TR-2.2: 重复/乱序/NaN/空快照不发布无效因子且有计数；C 原有 `test_lio_factor_bridge`、`test_reprojection_factor` 继续通过。

## Task 3: 实现 FL2 pose-6 因子更新器及数值测试
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 在 C 包内实现不依赖 ROS 的 `Fl2Pose6Updater`：输入 FL2 `StatesGroup` 可共享的轻量姿态/19×19 协方差视图、VisualFactor 和 host stamp。
  - 支持 m 维重投影因子：调用通用 `accumulateReprojection`，把 6×6 H/b 映射到 FL2 误差状态 0–5；按当前 T_wi 重线性化，使用先验协方差和稳定 6×6 更新。
  - 支持 6D 位姿因子时使用消息 H 与明确残差方向；只更新 `rot_end/pos_end`、对应速度/bias/gravity 协方差交叉块和 6×6 协方差，不改变其余状态值。
  - 实现 sequence 去重、未来因子等待、过期/错误 body/NaN/不足观测/修正限幅/信息上限；记录 applied/rejected/stale/duplicate 和更新前后位姿。
- **Acceptance Criteria Addressed**: AC-3, AC-5
- **Test Requirements**:
  - `rule` TR-3.1: 零残差状态逐位不变；非零合成重投影/位姿因子的平移和旋转更新方向与残差下降一致，有限差分验证所用 J 的符号和外参杆臂。
  - `rule` TR-3.2: Joseph/对称化后的协方差有限对称；非法 body、过期、NaN、太少点、超限修正均拒绝且状态不变；重复 sequence 不二次更新。
  - `rule` TR-3.3: 单元测试明确验证只写 pose-6 状态，速度、bias、重力、曝光数值不变。
- **Completion Evidence**:
  - `test_c_factor_conversion` 4/4、`test_fl2_pose6_updater` 6/6 通过；覆盖零残差、平移/旋转、8 点重投影、错误 body/过期/NaN/超限、重复 sequence 幂等、未来因子不消费，以及非 pose 状态不变。
  - 尚未完成真实 FL2 节点的合成因子 applied trace：节点首帧稳定性问题见 Task 4，不能以单元测试替代 TR-4.2。

## Task 4: 实现 C 专属 FL2 LIO 宿主与 LioFrame 发布
- **Status**: `blocked`（代码已实现；首帧段错误未定位）
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 新增 `fl2_c_lio_node`：复用 `LIVMapper` 的原传感器同步、`vio_update_en=false` 调度和 `lio_update_hook`，在 C 目录完成因子订阅、更新器调用、统计与 trace。
  - 继续发布统一 LioFrame，字段与 `makeFl2LioFrame` 保持一致；可复用该公共转换函数。若需要 corrected odom，新增独立 topic/CSV，不改变原 `/aft_mapped_to_init` 的已发布历史语义。
  - 在启动日志和 manifest 写入 `state_update=pose6-only`、`timing=deferred-post-lio`、`map_effect=next-frame-no-map-rewrite`、`body_frame=imu`。
  - 保证因子回调与 LIO 线程之间只有有界最新消息和互斥快照，不在传感器回调中执行重投影优化。
- **Current Evidence (2026-12-06)**:
  - Release 目标可编译；正式矩阵 `/tmp/c_group_matrix_final_1206/fl2_c` 中节点退出码 245（SIGSEGV），`lio_last_frame=null`，无 corrected TUM 数据行。
  - 多次复现位置为首帧 `VoxelMapManager::StateEstimation` 内 `free(0x131)`，早于 `lio_update_hook`；`host_enabled=false` 也崩。
  - C/control 的链接库集合、编译宏和运行参数（除 frame topic）一致；D 原样 main 的临时对照可跑到后段。尚未证明是 FL2 潜在堆破坏被二进制布局触发，也未完成 C 包内修复。
  - 因此 TR-4.2/TR-4.3 未通过；不得将本目标标记为可用或用 D 节点结果替代。
- **Acceptance Criteria Addressed**: AC-3, AC-4, AC-5
- **Test Requirements**:
  - `rule` TR-4.1: 目标在 FAST-LIVO2 可用时构建；无 FL2 依赖时给出明确 disabled 状态而非编译/运行假成功。
  - `rule` TR-4.2: 用合成 LioFrame/VisualFactor 或短 bag 探针证明节点确实调用更新器，产生 applied/rejected trace 和 raw/corrected 位姿；关闭注入时无状态写入。
  - `rule` TR-4.3: C/VIO 不发布因子时 LIO 继续出帧，进程无崩溃、死锁或非有限位姿。

## Task 5: 接通 Super-LIO + C 并固定 body/外参语义
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 通过启动参数复用现有 `super_livo_split_bridge`，不编辑其源码；依据当前 Super-LIO 已验证的 T_wl 状态路径，C exporter 对该组发送 `body_frame=lidar`，FL2 组仍发送 imu。
  - Super-LIO 组固定 `split.super_state_pose_is=lidar`，C exporter 从 LioFrame 的 T_wi+T_il 生成 T_wl 历史，并以 `T_lc=T_il^-1*T_ic` 作为 T_bc；共享 D YAML 中不一致的旧 T_il 由 C 参数覆盖。
  - 核对 `T_il/T_ic` 来源、图像 offset、world cloud 开关和因子 max_age；保留 bridge 默认关闭注入，仅在 C 实验组显式打开。
  - 实测采用 `lidar+T_lc`：Super-LIO 的 LioFrame `state.odom` 为 T_wi，C exporter 用消息内 T_il 生成 T_wl 历史，并以 `T_il^-1*T_ic` 为 T_bc。
- **Acceptance Criteria Addressed**: AC-2, AC-4
- **Test Requirements**:
  - `rule` TR-5.1: 启动前配置检查能发现 body_frame 不一致、缺失 T_ic 或非法外参；合成帧证明 C host 历史与桥状态使用同一时间/坐标口径。
  - `rule` TR-5.2: 短 bag 中桥收到 C 因子时产生 applied/rejected/stale/duplicate 计数；无有效 C 因子时如实为 0，不修改 Super-LIO 源码或轨迹 SHA 基线。

## Task 6: 实现四组顺序矩阵、独立 domain 和 manifest/summary
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 4, Task 5
- **Description**:
  - 在 C 包 `scripts/` 新增分组运行入口，支持 `fl2_vio|fl2_c|super_vio|super_c|all`、`PLAY_SECONDS`、`BAG`、`OUT_ROOT`、`CPU_SET` 和可选 `RATE`。
  - `fl2_vio` 复用 D 的现有脚本但独立 OUT/DOMAIN；`fl2_c` 使用 C 专属节点/exporter；`super_vio` 使用现有 compose 或明确等价的 D 启动命令；`super_c` 使用 Super-LIO 桥 + C exporter。
  - 每组只清理本脚本记录的 PID，设置 QoS override、LD_LIBRARY_PATH、ROS_DOMAIN_ID、CPU 亲和性；跑批期间不编辑正在执行的脚本。
  - 生成 `manifest.json`（或等价结构化文件）与 `summary.md`，记录拓扑、来源、map_mode、body_frame、注入开关、deferred 限制、参数/标定哈希、代码版本、bag、时间偏移、退出码和统计。
- **Acceptance Criteria Addressed**: AC-4, AC-5
- **Test Requirements**:
  - `rule` TR-6.1: `bash -n`/Python 语法和参数解析通过；非法 group、缺失 bag/标定或重复 domain 在启动前报错。
  - `rule` TR-6.2: dry-run 能展开四组命令和输出路径而不启动进程；实际运行后每组都有机器可读 summary，缺失计数标为 null 而非伪造 0。
  - `rubric` TR-6.3: manifest 可解释性；scale 1–5；anchors 1=无法知道实际组合，3=有拓扑和帧数但缺时间/地图/注入语义，5=AC-5 要求字段齐全且明确非精度结论；threshold >= 4；证据为一次完整矩阵产物。

## Task 7: 构建、19 项既有回归和四组短 bag 验证
- **Status**: `in_progress`（四组已跑；FL2 真实消费验收阻塞）
- **Priority**: high
- **Depends On**: Task 6
- **Description**:
  - 以受限并行构建 C 新包及受影响目标，运行新增测试、C 既有 19 项相关测试和 D `test_split_types`；记录已知 `test_init_aligner` 遗留状态，不把它混入通过数。
  - 使用同一短 bag/QoS/offset 顺序跑四组；若首包延迟导致零帧，按既有经验延长启动/播放窗口并保留首次结果，不反复选择性重跑。
  - 对零 C 快照组使用合成探针单独验证 FL2/Super-LIO 消费路径；对真实 bag 只报告实际 published/applied。
  - 比较四组帧连续性、无点/无位姿/坏图、因子接受/拒绝、轨迹记录和错误行；不做未对齐 ATE 排名。
- **Acceptance Criteria Addressed**: AC-1, AC-3, AC-4, AC-5
- **Test Requirements**:
  - `rule` TR-7.1: 构建退出码 0；新增测试全过，既有 C 因子桥/深度/ESKF/Python 回归通过；任何未执行项明确标注。
  - `rule` TR-7.2: 四组均有运行结果和日志，LIO 在无视觉因子时持续输出；至少一条合成或真实 C 因子在 FL2 与 Super-LIO 各自宿主产生可审计的消费记录。
  - `rubric` TR-7.3: 结果诚实度；scale 1–5；1=把接收/发布当精度提升，3=有计数但混淆合成与真实因子，5=明确区分链路冒烟、合成注入、真实有效因子与未验证的精度/实时性；threshold >= 4。

## Task 8: C 目录使用说明、差异隔离和交付证据
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 7
- **Description**:
  - 在 C 方案 README 或新包 README 写明构建、source 顺序、四组命令、输出字段、已知限制和故障排查。
  - 将矩阵结论追加到 C `ITERATION_LOG.md`，记录通过/失败/阻塞，不把未跑完整 bag 写成精度结论。
  - 逐文件检查 diff/status；只暂存或报告本轮允许的 C 目录与 `.trae/specs/c-fl2-group-adapters` 文件，不包含 D/A/B/Super-LIO/FL2 的既有修改、构建产物或数据。
- **Acceptance Criteria Addressed**: AC-1, AC-5
- **Test Requirements**:
  - `rule` TR-8.1: 按 README 从干净 shell 可执行构建与 dry-run；文档中的话题、可执行名和输出路径与实际一致。
  - `rule` TR-8.2: `git diff --name-only`、未跟踪文件清单和提交范围（若用户另行要求提交）均无越界；无 `ws/build/install/log`、PCD、bag 被纳入。
  - `rubric` TR-8.3: 交付说明完整度；scale 1–5；anchors 1=无法复现，3=能运行但限制不清，5=构建/运行/矩阵/限制/结果位置齐全且能避免误称闭环等价；threshold >= 4。
