# C 方案长期稳定米制介入 - 实施计划

## Task 1: 固定基线、射线约定与结构化证据
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 记录当前 HEAD、scoped diff、二进制和实验配置；不回滚既有改动。
  - 统一 `bearing/rho`、`bearing.z()/rho`、相机点范数及 `worldPointFromBearingAndCameraZ` 的使用边界。
  - 为 C 帧/KF/快照和 exporter 深度查询补充可关联的 `run/generation/host_stamp/pose_source/depth_source` 证据；复用现有本地日志和 CSV，不引入新采集服务。
- **Acceptance Criteria Addressed**: AC-1, AC-7
- **Test Requirements**:
  - `rule` TR-1.1: 非单位 bearing 与已知 z/rho 的合成用例覆盖所有新增换算；非有限、rho<=0、z<=0 被拒绝；CTest 通过。
  - `rule` TR-1.2: `git diff --check` 通过，变更清单列出文件、表达式前后差异和默认开关；基线信息写入新 run 目录。
- **Notes**: 首个逻辑 diff 若用于排障，只能是诊断/测试；不在证据不足时继续放宽门限。

## Task 2: 扩展只读 LIO 米制宿主查询契约
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 在 C 公共接口增加可选的米制宿主位姿查询：按图像/KF stamp 返回插值的 LIO `T_wi`、`T_ic`、有效时间区间、来源和代际；保持独立 C 不设置回调即可运行。
  - exporter 从同一 `history_` 提供线程安全查询，明确 `framePoseTime` 与 `frameImageCutTime`，禁止用最近邻代替插值或外推。
  - 扫描查询绑定该 host stamp 对应扫描，限制时间差；LIO 历史 reset 增加代际并唤醒/失效旧查询。
  - 若现有消息缺速度等非必要字段，不扩展消息；当前帧位姿插值和 IMU 信息已足够初版。
- **Acceptance Criteria Addressed**: AC-2, AC-5, AC-7
- **Test Requirements**:
  - `rule` TR-2.1: 合成历史覆盖帧间插值、前/后越界、重复时间戳、最大间隔、非有限位姿、外参更新和 reset；所有异常返回无效而非钳制。
  - `rule` TR-2.2: C 回调与 exporter 的 host/camera/IMU 方向用已知平移和旋转的数值例子验证；同一 stamp 的 C 与 D 查询结果一致。
- **Notes**: 只做只读查询，不修改 LIO 状态方程；若发现必须改 D 更新端，先给出文件/字段/ABI 影响再实施。

## Task 3: 实现 C 的 LIO 米制跟踪前端
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 增加显式启用的 `lio_metric` 模式，与独立 bootstrap/VO/VIO 路径隔离；默认 off。
  - 每帧使用 LIO 米制位姿作为 host/current 投影几何和跟踪初值，C 继续负责选点、光度跟踪、异常点剔除、当前像素观测和质量证据；不让旧 C 任意尺度位姿覆盖米制几何。
  - 新 host/KF 使用 LIO 位姿；优先可靠 LIO 扫描深度，缺失时在米制基线上用现有光度深度搜索/三角化补足，并执行原有摄影/重投影和深度范围验收。
  - 无有效位姿时明确分类为 `metric_pose_unavailable`，不无界等待、不伪造位姿；恢复后可从当前帧重建 host。
  - 不降低现有光度、内点和深度验收标准，不减少正常特征数量。
- **Acceptance Criteria Addressed**: AC-1, AC-3, AC-4
- **Test Requirements**:
  - `rule` TR-3.1: 合成相机运动下，米制 host/current 投影、深度初始化和导出像素一致；尺度改变 LIO 平移时深度按米制变化而像素投影保持正确。
  - `rule` TR-3.2: 未启用模式时既有 pipeline 测试和默认配置不调用 pose/depth 回调；启用但无 pose 时不发布有效因子且可在历史恢复后继续。
  - `rubric` TR-3.3: 短窗连续性；scale 1–5；1 = 点池再次不可逆清零，3 = 可恢复但长断档，5 = host、候选、跟踪和新点持续衔接；阈值 >=4，证据为逐帧原因统计。

## Task 4: 统一地图代际、重置和关键帧生命周期
- **Status**: `completed`
- **Notes**: R1 认定 TR-4.1 原完成证据不成立，由 I-1/I-2 修复后重新关闭。
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 将 host ID、host stamp、位姿/外参代际、深度来源、失败计数和因子缓存绑定到同一地图代际。
  - 处理 C 重置、LIO 历史 reset、图像跳帧、旧 host 边缘化和过期缓存；禁止旧 ID/旧世界时间进入新快照。
  - 保留独立 C 的 `resetToBootstrap` 修复；米制模式使用独立的重建/恢复逻辑，避免清空后进入不适用的单目 bootstrap。
- **Acceptance Criteria Addressed**: AC-2, AC-4
- **Test Requirements**:
  - `rule` TR-4.1: 自动测试连续两次 C reset 与一次 LIO reset，验证 ID 复用不会命中旧 host stamp、旧深度或旧代际因子。
  - `rule` TR-4.2: 失效 host、过旧 host、缺失金字塔和无足够基线均被显式拒绝；恢复后新快照 generation 单调递增。
- **Completion Evidence (2026-12-12; R1 后重新关闭)**:
  - **R1 更正**：本段替换原先不充分的 TR-4.1 关闭依据；下方历史记录中的分散测试和“尚未完整覆盖”只代表当时状态，R1/P-R1-01 已认定它们不能满足同场景组合要求。最新关闭依据是 I-1 同场景链与 I-2 重启/耗尽测试。
  - TR-4.1：`MetricLifecycleTest.TwoCResetsThenLioResetKeepOneContinuousGenerationChain` 在同一真实 C 前端连续执行 C reset/recover×2，再将 LIO generation 1→2 并 reset/recover；逐代断言 map generation 严格递增、obs 使用当前 host generation/stamp、rho 有限为正、旧 `(landmark_id,host_stamp,generation)` 组合不复活。`test_lio_reset_export.cpp` 的同一链随后进入真实 exporter claim/reset 状态机，验证旧 claim 失效且迟到完成不删除同 key 新 payload。`CSequenceRestart...` 另外覆盖 C estimator/进程 sequence+map generation 同时回退时清空 retry/payload/高水位并保留仍连续的 LIO history；ID 耗尽测试验证 signed overflow 前显式 map reset、generation 前进和新代际低 ID 重新分配。
  - TR-4.2：`InvalidExpiredBaselineAndInvisibleHostsAreExcluded` 分别断言同位置基线不足、空金字塔、host 过期、超过最大基线、点不可见时 refs/candidates/obs 被排除及原因计数；恢复后 pose 有效、generation 一致并继续处理。既有 `LioGenerationChangeRebuildsAndPublishesOnlyNewHosts`、旧 history 不钳制和 `stale_generation` 发布前拒绝仍保留。最终 Release C-only exporter CTest 3/3，C CTest 13/13。

## Task 5: 打通米制因子快照与 D 导出
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 3, Task 4
- **Description**:
  - 快照携带模式/代际及每个观测的 host stamp、归一化射线、当前 uv、rho/质量和可用的米制深度信息；保持 D 可重新查询并校验深度。
  - `scale_valid` 在米制锚定模式下由有效 LIO host 几何/深度决定，不再等价于“旧 VIO 对齐成功”；独立 VO 的未验证 rho 仍不得作为米制深度。
  - exporter 对每个 ray 使用自己的 host stamp 查询位姿/扫描，保留现有重试与 reset 队列；修正深度统计、`c_z` 和日志口径。
  - 复核 `fromHostRays` 的固定世界点、host 插值、质量、min_obs 和时间门；不为提高数量放宽这些门。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-5
- **Test Requirements**:
  - `rule` TR-5.1: 集成测试证明未对齐的 C 快照在有效米制锚下可导出；无深度/无 host/旧代际仍被拒绝。
  - `rule` TR-5.2: 已知 LIO 位姿、外参、bearing 和 z 时，消息中 `point_w`、`ray_camera`、`host_stamp`、`depth` 与数值预期一致。
  - `rule` TR-5.3: 重试队列在 LIO 数据晚到、历史 reset 和重复快照下不重复发布旧代际数据。

## Task 6: 全量构建、CTest 与静态差异检查
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1–5
- **Description**:
  - 在既有 `build_c_current`、`build_c_exporter` 中以 `--parallel 1` 构建；同步复制 exporter ELF 与 `libvisual_factor_adapters.so` 到独立 `vfa_fixed` 前缀。
  - 清理可能污染外部深度测试的环境变量后运行全量 CTest；运行 exporter/adapter 相关测试和 `git diff --check`。
  - 汇总本轮改动、表达式前后差异、默认开关、ABI/消息影响和未覆盖风险。
- **Acceptance Criteria Addressed**: AC-3, AC-7
- **Test Requirements**:
  - `rule` TR-6.1: 原有用例和新增用例全部通过，无新增编译警告导致的错误；复制后的 ELF 可加载，无 undefined symbol。
  - `rule` TR-6.2: 变更摘要覆盖所有 scoped 文件；既有无关修改未被回滚，B 未被读取或修改。

## Task 7: 同窗口串行 A/B 与机制迭代
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 6
- **Description**:
  - 使用相同 bag 区间、`PLAY_SECONDS/RATE`、CPU 核组、图像偏移和深度配置运行旧路径/新米制路径；每次新 tag、新目录，不覆盖旧 run。
  - 对比有效 pose/深度查询、点池、跟踪内点、KF/host 数、重建/重置、快照/导出/applied 和时间断档。
  - 若失败，先依据新增证据修正对应契约或几何问题；不得通过降低匹配/内点/深度标准解决。短窗结论只用于机制判断。
- **Acceptance Criteria Addressed**: AC-4, AC-5, AC-7
- **Test Requirements**:
  - `rule` TR-7.1: 至少完成一组可比较的同窗口 A/B；保存命令、环境、bag 区间、退出码、日志和统计脚本输出。
  - `rubric` TR-7.2: 连续介入质量；scale 1–5；anchors 同 AC-4；阈值 >=4。若未达到，保持任务 in_progress 并记录具体阻断证据，不宣称长期稳定。
- **Completion Evidence (2026-12-12)**:
  - TR-7.1 通过：`CALIGN_ab55off` 与 `CALIGN_ab56on` 使用同一 portable 节点/exporter、同一 Retail bag 起点、前 100 墙钟 s、0.5×、CPU 4–7、offset 0.1、`init_only`、rotation prior 100；唯一显式变量为 `depth.lio_metric=false/true`。manifest 记录请求/实际开关，off 无 `[cmf]` 帧，on 有米制 trace。两组均 `play_rc=124`（manifest `play_seconds=100` 的预期截断）、`launch_wait_rc=0`、0 死亡/段错误/fatal/IMU loopback，`valid_for_parameter_comparison=true`。对比保存于 `/home/ywj/slam_data/output/c_test_opt_20261211/ab55_ab56_comparison.json`。固定后初始化窗口为 946685448.599516–946685486.999520（38.400 s，从两组最早 export 的较晚者到共同 C 轨迹终点）：off/on published 39/230、applied 27/139；off 最后 published/applied 距窗口末端 28.600/29.100 s，on 仅 0.100/0.200 s。另有双方成功 published 的 8.901 s 交集，off/on 为 39/55 published、27/33 applied；该交集不包含 off 后续终止性静默，不能单独用于连续性结论。两种窗口均为事后口径，不是预注册完整区间 A/B。
  - TR-7.2 自评 **4/5**：完整 `metric52full` 的 660 帧中 pool=0 为 0，627 帧跟踪成功，最长 track-fail 连续约 0.30 s；2 次可恢复 map reset，三个 generation 均约 0.10 s 恢复，前/中/后持续选点和新点。未给 5 分是因为仍有 2 次视觉失败重建及 31 帧 `visual_lio_geometry_gate` 拒绝。未放宽匹配、内点、深度或时效门限。该分数和“长期稳定”表述仍需独立 Review 复核。
  - 对照数量：off/on published 39/297、applied 27/197，最大 published 间隔约 1.60/0.70 s，最大 applied 间隔约 1.60/1.00 s，均无 >3 s 断档。`ab53off/ab54on` 因运行脚本未显式关闭环境变量而实际均为 on，只保留为重复机制证据，不作为本 TR 的 off/on 对照。

## Task 8: 完整 Retail、PCD 交付与独立审查
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 7
- **Description**:
  - 机制达标后运行完整 Retail 串行回放，检查前/中/后段 KF、因子导出和 LIO applied、节点健康、轨迹 z 漂移及最大断档。
  - 在该 run 对应输出目录生成完整彩色 PCD；重新加载核验点数、16 字节/point 或实际 point_step、payload、XYZ、RGB、NaN/Inf 和容量，记录 SHA256。
  - 汇总同 run 轨迹与覆盖；无真值不报告 ATE/精度提升。进行一次只读独立代码审查并处理可执行问题。
- **Acceptance Criteria Addressed**: AC-5, AC-6, AC-7
- **Test Requirements**:
  - `rule` TR-8.1: 完整回放正常结束或明确记录外部中断；覆盖统计包含导出/applied 时间序列与最大断档，所有结论关联同一 run。
  - `rule` TR-8.2: PCD 重新加载核验通过并保存摘要；精度汇报未复用旧 PCD，未把 LIO host 轨迹当作 C 精度。
  - `rubric` TR-8.3: 证据与结论可信度；scale 1–5；anchors 同 AC-7；阈值 >=4；证据为 run 清单、日志、CSV、PCD 核验和独立 review。
- **Final Evidence (2026-12-12)**: R2 曾判 FAIL（P-R2-01 同 key claim 无效、P-R2-02 尺度未穿前端/export、P-R2-03 深度归因错误）。I-6～I-8 已完成：真实同 key/epoch 旧 completion 隔离、真实前端→exporter→ROS 三尺度公共 ID 断言、深度恒等式更正。最终复跑 C 13/13、D 2/2、C-only Release exporter 3/3（`test_lio_reset_export` 约 1.2–1.4 s），scoped diff/ldd 通过。生产发布逻辑未因 R2 改变，仅新增 test-only payload 查询，故无需仅为测试补强重跑 bag；`metric57final` 仍是最终完整运行证据。**全新独立 Review R3 已 PASS、无 P-R3 finding，AC-4=4/5、AC-7=4/5，明确可关闭 Task 8；最新审查见 `review.md` Review R3。**

## Completion Evidence (2026-12-11)

> 以下为按时间保留的历史证据与当时未决状态，不是最新结论。后续阻断已由 R1/R2 整改及 `metric57final` 处理；当前所有 Task 1–8 完成，最新独立结论为 `review.md` 的 R3 PASS。

- 构建与测试：`build_c_current` 全量构建通过，13/13 CTest 通过；`test_visual_adapters` 与 `test_snapshot_retry` 通过。本次编辑文件 `git diff --check`、尾随空白和冲突标记扫描通过。既有 `ITERATION_LOG.md` 的无关空白问题未触碰。
- 关键契约修复：
  - 有效 LIO 扫描深度参考评分失败时不再落入单目 `searchDepth`；只有无有效扫描深度时才使用米制 stereo。观测来源区分为 `lio_scan` / `metric_stereo`。
  - exporter 对扫描 z 与 C 光学轴深度比超出 `[0.5, 2.0]` 的米制射线拒绝替换/导出，新增 `depth_inconsistent` 统计；旧路径不启用。
  - 跟踪可见性过滤与 `point_indices` 合并为同一趟，修复 oov 跳点后 `inlier/uv` 与 host/rho 错配。`metric12a` 探针最大重投影由 `metric11a` 的 19118.5 px 降至 379.5 px，p95 由 1631.7 px 降至 7.1 px。
  - 增加大基线 host 资格诊断/过滤（默认 4.0 m，可配置 `depth.lio_metric_max_track_baseline_m`），候选不足判定改用可见 `track_points`；`landmark_id` 已写入米制观测。
  - LIO generation、图像时间倒退和外参变化会开启新地图代际；外参 reset 有独立单元测试。图像队列对确定 `Unavailable` 立即丢弃，队首 Waiting 时清理后续已超时项，保持严格 FIFO。
- 完整 run：`/home/ywj/slam_data/output/c_test_opt_20261211/runs/CALIGN_metric18full`，`play_rc=0`、`valid_for_parameter_comparison=true`、IMU loopback=0。导出 469，accepted/applied 311；accepted 时间约 438.3–572.5 s，最大断档 2.7 s，无 >3 s 断档。一次持续视觉失败 map reset；无 >10 s 因子断档。
- 残差边界：accepted 因子 `r_same_before_mean_px` 全量中位 3.912、p95 7.56、max 11.24；按 430–448/448–462/462–477/477–492 s 窗口中位数约 1.00/1.88/3.67/4.75 px。SSE after/before≈0.9641。无真值，不能据此声称 ATE 或精度提升；后期残差上升仍需解释。
- PCD：同一完整 run 的 `CALIGN_post_colored.pcd` 独立 binary reload 通过；2,312,217 点，point_step=16，payload=36,995,472 字节且容量精确；XYZ 全部有限，2,312,217 点 RGB 均非黑；xyz 范围约 [-39.8616,-90.3711,-3.2064] 至 [56.2831,26.1381,17.3833]。SHA256 `4d09871a9f790b500b5a7760301d1105c738dcc1560d0dc7c89a751dc36293eb`。
- 未决阻断：
  - LIO 节点在 SIGINT 后仍有 SIGSEGV。gdb 显示主线程位于 `LIVMapper::~LIVMapper()` 内 `shared_ptr<pcl::PointCloud<pcl::PointXYZINormal>>` 释放；切换到当前 third_party 源码重新构建的 ABI 匹配库后仍复现。`CALIGN_metric19noinject` 在 `INJECT=false`、无 C 因子注入的 60 墙钟秒对照中仍以 `exit code -11` 退出，因此崩溃与 C 因子求解无直接因果关系，但仍需单独排查实验诊断节点/LIO 生命周期。该对照 run 的 PCD 也已独立重载通过：574,591 点、16 字节步长、XYZ 有限、RGB 非黑。
  - Task 4 的“连续两次 C reset + 一次 LIO reset”集成自动化尚未完整覆盖；C reset 旧 ID 不复用、外参变化 reset 和既有 retry 队列测试已覆盖部分路径。
  - 当时尚未进行最终独立只读 Review；后续 Review 已完成，见下方追加证据与 `review.md`。
- 后续 rho/z 审计：修正 `searchDepth()` 斜射线范围为 `rho_min=bearing.z/max_depth`、`rho_max=bearing.z/min_depth`；修正换锚 `rho=bearing_new.z()/depth`。`visual_c_pipeline.cpp` 以 `p.norm()` 为径向距离的 `1/depth` 保持不变。`test_external_depth` 非主点用例按新网格重建参考图，未放宽容差；全量 13/13 CTest 再次通过。
- 独立 Review 后修复：
  - 米制图像队列非空时，后续已 Covered 帧也必须排入 FIFO，禁止越过 Waiting 队首；仅由 drain 顺序提交。
  - `FactorSnapshot`/`MetricFrameReport` 携带本次 pose 的 `T_i_c`，exporter 对米制快照的 retry、host 深度查询和 `fromHostRays` 固定使用该外参，不再混用更新后的 `T_ic_`。外参变化测试新增 report 断言。
- 最终完整 run（对应上述 review 修复）：`/home/ywj/slam_data/output/c_test_opt_20261211/runs/CALIGN_metric23full`，`play_rc=0`、`valid_for_parameter_comparison=true`、IMU loopback=0。导出 437，accepted/applied 303；accepted 时间约 438.9–572.2 s，最大断档 7.9 s，2 次 >3 s 断档、无 >10 s 断档，5 次持续视觉失败 map reset。全量 before residual 中位 3.243、p95 9.03、max 22.45 px；SSE after/before≈0.9573。由于存在长断档，Task 7 的连续性 rubric 不能判为 >=4，Task 7/8 保持 in_progress。
- 断档定位：同一 run 的 exporter trace 在 503.999、505.899、511.199 s 仍记录 `published`；D `factor_trace.csv` 对 sequence 214/215 记录 `stale`，`factor.stamp-host_stamp` 约 -1.0/-0.5 s。该段至少涉及 D 接收/处理时效，不能全部归因于 C 跟踪或 rho；未通过放宽因子时效、匹配、内点或深度门限掩盖。
- 最终 PCD：同一 `CALIGN_metric23full` 的 `CALIGN_post_colored.pcd` 独立 binary reload 通过；1,768,552 点、point_step=16、payload=28,296,832 字节且容量精确；XYZ 非有限=0，RGB 非黑=0；xyz 范围约 [-39.6587,-90.4391,-2.3899] 至 [75.0393,30.9167,16.9631]。SHA256 `2705d4068b0191ad9fbf3e0347518bba960d35ca5b73f8367e42d620c1c5c12d`。
- 中间 run：`CALIGN_metric20b` 为有效 100 墙钟秒机制 run；`CALIGN_metric22full` 有效但早于最后 FIFO/外参修复，不能替代 `metric23full` 作为最终代码证据。`metric20a` 与 `metric21full` 因 IMU loopback 环境无效，只作机制参考。
- 未决阻断：Task 4 的“连续两次 C reset + 一次 LIO reset”集成自动化尚未完整覆盖；LIO 节点 SIGINT 后 SIGSEGV 仍在无 C 注入对照中复现；最终连续性和节点健康未通过。独立只读 Review 已完成，结论与未决项见 `review.md`。
- 2026-12-12 性能根因与修复：`metric23full` 的 stale 断档进一步定位到 exporter 每快照深拷贝最多 120 帧扫描，以及每射线重复遍历整帧世界点云。`ScanFrame` 改为 `shared_ptr<const>`，快照/深度 context 只复制句柄；新增 `ProjectedDepthIndex`，同一 host+scan 只投影分桶一次，查询保持原像素半径、深度范围和最小 z 规则。`test_depth_service` 新增 1200 组随机像素及斜射线与旧全云实现的 valid/z/reason 等价测试并通过；`test_visual_adapters`、`test_snapshot_retry` 通过。`c_factor_exporter` 显式使用当前 `fast_livo_split/include` 源码头，避免继续依赖旧安装头。
- 性能机制验证：`CALIGN_metric24a`（200 墙钟秒、0.5×、有效、loopback=0）覆盖原 500–515 s 故障段，accepted 288，最大断档 1.7 s、无 >3 s 断档。`CALIGN_metric35full` 导出 561、accepted/applied 376，最大断档 1.6 s、无 >3 s 断档、3 次 map reset，before residual 中位 3.958、p95 8.45 px；但 IMU loopback=123、`valid_for_parameter_comparison=false`，只能作为机制证据。其 PCD 独立读取检查为 2,066,309 点、16 字节步长、payload 精确、XYZ 全有限、RGB 全非黑，SHA256 `e6ed267e25784acae210c3a7a71907fe5dacafce2287a33bfb74c2f50fe6f7cf`。
- Task 4 进展：新增 `ConsecutiveResetsAdvanceGenerationAndNeverReuseIds`，连续两次视觉失败 reset 后 generation 严格递增、旧/新 landmark ID 不交叉、恢复后的观测属于新代际；全量 13/13 CTest 通过（当前共 8 个 metric 用例）。LIO reset 的完整 ROS 回调集成仍未覆盖。
- SIGSEGV 证据：gdb 将普通构建崩溃定位到 `LIVMapper::~LIVMapper` 释放 `this+0x2998`，即 `feats_down_body`；ASAN 将崩溃定位到 `VIOManager::~VIOManager` 内 `delete visual_submap` 后释放其 vector。`VISUAL=none INJECT=false` 的纯 LIO 35 秒回放仍复现，故与 C 因子/exporter 无关。曾试验 `feats_down_size_`/实际点云长度一致性检查和尺寸不符提前 return，但所有诊断 run 均未报告 mismatch；独立 Review 指出提前 return 后调用方仍可能发布 odom/更新地图，因此该试验性修改已完整反向撤回，不留在最终变更中。“split 模式跳过 initializeVIO”实验也已回退。尚未定位最终堆破坏或析构顺序根因，节点健康仍阻断验收。
- 独立 Review 追加：常规 cell 枚举、z 剪枝、失败原因、共享扫描/retry 生命周期均未发现等价性问题；发现极端有限像素转 int64 可溢出，已增加 `queryIsRepresentable`，不可表示时返回 `unrepresentable_query` 并由 exporter 回退旧全云扫描；`1e300` 回归通过。Review 指出的图像尺寸跨线程/裁剪口径是既有问题，本轮未扩大修改。`CALIGN_metric36full` 因 IMU loopback=158 且 `host_trajectory_implausible=true` 无效，不作为有效完整 run；最新极端坐标防护也尚未做新的完整回放。
- README：`solution_c_high_precision_vio/README.md` 已更新为独立 VIO + LIO 米制双路径、当前参数/单位约定、13 个 CTest、深度索引与最新连续性证据，并明确无精度收益和 SIGSEGV 边界。
- 实验隔离：未读取、修改、回滚或运行 B 方案及 `b_factor_exporter`；未 commit/stage/revert。`d_metric_diag/src_tree` 与 `d_metric_diag` 下的 gdb/ABI/ASAN 构建仅是实验副本，其中 parity hooks 排除和参数去重不属于正式工作区 D 修复。

## Completion Evidence (2026-12-12 收尾)

### 分配 ABI 根因、修复与健康门禁

- 根因证据：native AVX/Eigen 为 32/32、`EIGEN_MALLOC_ALREADY_ALIGNED=0`，系统 PCL 1.12 的显式 VoxelGrid/点向量存储走 16 字节 malloc-compatible 路径；崩溃发生在点云替换/析构的 aligned free。无 C 注入也复现，排除 C 因子为直接原因。
- 正式修改：`third_party/FAST-LIVO2-ROS2/CMakeLists.txt` 的 `FL2_ENABLE_NATIVE_ARCH` 默认 OFF；`solution_d_fastlivo2/ws_src/fast_livo_split/CMakeLists.txt` 的 `FAST_LIVO_SPLIT_FL2_NATIVE_FLAGS` 默认 OFF。旧 cache 必须显式重配。`test_split_types` 在已核实的 x86_64 系统 PCL 配置下断言 16/16/malloc-already=1，并执行真实 VoxelGrid filter + 移动替换 + 析构。
- 验证：`CALIGN_segv50portable` 纯 LIO 与 `CALIGN_metric52full` 完整 C+LIO 均为 0 死亡、0 段错误、0 fatal；`metric52full` 另有 0 IMU loopback。实际运行 `/proc/<pid>/exe` 已核对为 `overlay_portable/fl2_lio_node` 与 `vfa_reset/c_factor_exporter`，见 run 的 `runtime_verification.txt`。
- 实验 summarizer：实际调用的 `/home/ywj/slam_data/output/fl2_c_vio_improvements_20261208/tools/summarize_group.py` 现将 `process_died_count>0`、`segv_count>0`、`fatal_count>0`、非预期 `play_rc/launch_wait_rc` 纳入 `valid_for_parameter_comparison=false`。仅 `play_rc=124` 且 manifest `play_seconds>0` 视为预期截断；`segv37current` 重新判定为无效，`metric52full` 有效，`ab55off` 预期截断且有效。

### 最终完整 run：`CALIGN_metric52full`

- 配置/退出：完整 Retail bag 135.470 s，0.5×（约 271 s）小于 `PLAY_SECONDS=300`，`play_rc=0`、`launch_wait_rc=0`，自然播放完成；不是超时截断。`valid_for_parameter_comparison=true`，`host_trajectory_implausible=false`、`vio_blocked=false`。
- 覆盖：627 个有观测快照且全部 published，394 applied；published 首末 946685438.400–946685572.700，span 134.300 s，最大 gap 1.200 s；applied 首末 946685438.600–946685572.900，span 134.300 s，最大 gap 1.800 s；两者 >3 s/>10 s 均为 0。前/中/后 published 232/205/190，applied 159/124/111。原始 CSV 与 `continuity_analysis.json` 同目录。
- 跟踪：660 个 `[cmf]` 帧，627 帧 `ok>0`，pool=0 为 0，cand=0 仅 1 帧，最长连续 track-fail 0.300 s；新点总计 20,522。深度必须按阶段区分：① `[cmf]` 359 个建 host 帧的 `dq/dhit=254,401/77,544`，未通过 external/范围门的 `dq-dhit=176,857`，其中包含 external no-hit 和 z>30 m；`dhit` 在光度参考评分前计数，不包含后续 reference/export consistency 拒绝；② `c_export_trace.csv.external_depth.csv` 共 254,401 次原始 external 查询，`valid=77,648`、`no_projection_hit=176,753`，另有 104 条 valid 但 z>30 m 被范围门剔除，故 `77,648-104=77,544`、`176,753+104=176,857`；③ 627 个 published snapshot 的 export 汇总为 observations=122,260、depth_hit=107,331、depth_miss=14,929，另有 `depth_inconsistent=30,388`。`landmarks.csv` 的 152,648 行是 D 深度增强前的 C snapshot 行，不能当作 LIO hit。map generation 1/2/3 分别 125/173/362 帧，均约 0.10 s 内首次恢复跟踪；前/中/后 new points 6,846/8,142/5,534，map rebuild 1/1/0。详见 `tracking_continuity.json` 与 I-4 重算记录。
- 轨迹边界：C post-visual 818 行、134.800 s、最大速度 1.351 m/s，终点约 (-0.029, 0.022, 0.0014) m，z 范围约 -0.0036–1.0705 m；仅作同 run 健康/连续性检查，不是 ATE、绝对精度或闭环误差证明。
- 残差：`factor_trace.csv` 为 394 applied + 9 stale；`factor_debug.csv` 中 accepted=394，与 applied 一一对应。before mean px 中位 3.866、p95 9.032、max 11.480，SSE after/before=0.9690。不同门控集合与无真值意味着不能声称精度提升。
- PCD：`CALIGN_post_colored.pcd` 由同 run 生成并独立 binary reload；2,430,404 点，file bytes 38,886,650，payload 38,886,464 = n×16，XYZ finite 2,430,404/2,430,404，RGB nonblack 2,430,404/2,430,404；SHA256 `bfcbff2f94cb2c75b364861aedbd0e61bbfcf131a988e384115ef0df3fa1159f`。结果追加到同目录 `pcd_validation.txt`。

### 测试、限制与 Review gate（R3 已通过）

- 最终测试：C `ctest` 13/13；D `test_split_types` + `test_depth_service` 2/2；exporter `test_visual_adapters`、`test_snapshot_retry`、`test_lio_reset_export` 3/3。exporter 在 `vfa_reset` 前缀与运行一致的 `LD_LIBRARY_PATH` 下 `ldd -r` 无 undefined symbol。
- 本轮 scoped `git diff --check` 无新增空白错误；全仓 `git diff --check` 仍报告既有 `ITERATION_LOG.md:2173` 的 space-before-tab，未修改该无关内容。
- `metric51full` 因 IMU loopback=60 无效，只作机制证据；其 PCD 独立核验为 2,381,182 点、SHA `ea12c26d…17e01`。`metric52full` 不覆盖该 run。
- 完整 run 后曾增强测试断言和分析脚本；R1 remediation 又修改了 C ID 耗尽/快照代际字段与 exporter C-session restart 检测，因此在当时**尚未由新的完整回放验证**，不能倒填为 `metric52full` 已覆盖；该缺口随后已由 `metric57final` 补齐（见 Post-R1 段），R2 后仅 test-only 改动。A/B 两组的 exporter/adapter 哈希一致，manifest 除 `depth.lio_metric`、tag/domain/输出路径外无其他配置差异；但 manifest 的 LIO 哈希字段写死默认 `overlay`（`bfd4cf…`），而 A/B 脚本实际设置 `overlay_portable`，且运行结束后无 `/proc/<pid>/exe` 或 runtime 哈希，故 A/B 实际 LIO 二进制未能回溯证实。`metric52full` 的 `/proc` 权威记录为 portable `95840d…`，不能声称 A/B 与该完整 run 使用同一 LIO 二进制。
- Task 8 的 TR-8.3 证据完整度经 R3 复核为 **4/5**：同 run 原始 CSV、配置、运行时路径、健康、覆盖、轨迹、PCD 和哈希均可复查；扣分/限制是无本次 `/proc` LIO 哈希、无真值、未覆盖所有机器/PCL 组合，以及 A/B 实际 LIO 版本不能回溯证实。**全新独立 Review R3 已 PASS，Task 8 于 2026-12-12 关闭；历史 R1/R2 FAIL 保留在 `review.md`。**

## Review R1 Remediation Issues（2026-12-12）

## Issue I-1: 连续 C reset×2 后接 LIO reset 的同场景集成回归
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Discovered By**: Review R1 / P-R1-01
- **Description**:
  - 现有 `ConsecutiveResetsAdvanceGenerationAndNeverReuseIds` 与 `LioGenerationChangeRebuildsAndPublishesOnlyNewHosts` 分离，不能证明同一连续序列中两次 C reset 后再发生 LIO reset 时，旧 host stamp、深度、ID、地图/LIO 代际和在途因子不会串联。
  - 在 C 与真实 exporter 回调可行的集成层补同场景测试；若跨进程集成不可行，至少在同一 C 前端用例保存每代快照/观测并驱动真实 LIO 代际变化，再由 exporter 现有 reset 测试覆盖发布侧同 key 旧 claim。不得只重复两个独立用例。
- **Acceptance Criteria Addressed**: AC-2, AC-5
- **Test Requirements**:
  - `rule` TR-I-1.1: 单测试按“C reset/recover→C reset/recover→LIO generation 前进或时间倒退 reset/recover”执行，逐代记录旧 ID/host stamp/rho/深度与 snapshot generation；新观测只引用当前 LIO/map generation，旧 ID 不复活，旧 stamp/深度不可查询为新代际。
  - `rule` TR-I-1.2: 旧代际 snapshot/retry/claim 在 LIO reset 后完成时不得发布；同 stamp/sequence/key 的新代际 payload 不得被旧完成回调删除。最终 C 与 exporter 全量测试通过。
- **Implementation Evidence (2026-12-12)**: `test_lio_reset_export.cpp` 新增 `produceContinuousResetChain()` 与 `testConsecutiveCResetsThenLioResetChain()`：同一真实 `MetricFrontend` 顺序执行 C reset/recover×2、LIO generation 1→2 reset/recover，要求每代非空真实 observations、map generation 严格递增、host stamp 不回退、rho 有限为正；随后把第 2 代旧 snapshot 送入真实 exporter `onSnapshot` 并取得 in-flight claim，执行真实 LIO 时间倒退 reset，旧 claim 失效；同 stamp/key 的新代际 payload 保留，旧 claim 的迟到 completion 不删除它。最终 `build_vfa_final` C-only 三测试 3/3 通过，其中 reset 用例 2.54 s。

## Issue I-2: landmark ID 回绕与 estimator/进程重启边界
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Discovered By**: Review R1 / P-R1-02
- **Description**:
  - AC-2 明确要求“ID 回绕/重启”，当前只有单调计数和 map reset，没有 `INT64_MAX` 后继、回绕冲突或 estimator/进程重启测试。
  - 优先以测试注入初始 `next_point_id_` 和重启代际；若发现递增会溢出或复用仍存活 ID，做最小修复。进程重启后 LIO/exporter generation 或时间倒退必须使旧缓存/旧快照失效，不能依赖 ID 本身全局唯一。
- **Acceptance Criteria Addressed**: AC-2
- **Test Requirements**:
  - `rule` TR-I-2.1: 注入 `INT64_MAX-1` 附近 ID，连续创建新点并验证有定义的安全行为：不发生 signed overflow、不与存活 ID 冲突；若选择拒绝分配，必须显式 reset/清空并递增 map generation，不得继续发布歧义 ID。
  - `rule` TR-I-2.2: 模拟 C estimator 重建/进程重启后收到旧 host stamp、旧 LIO generation 或旧 key snapshot，验证旧 history/depth/retry/claim 被拒绝；新代际相同数字 ID/stamp 不命中旧 host 几何或旧因子。
- **Completion Evidence (2026-12-12)**: `MetricLifecycleTest.LandmarkIdExhaustionResetsMapBeforeSignedOverflow` 从 `INT64_MAX-1` 注入，先分配至 `INT64_MAX`，下一次处理在溢出前执行 `resetMap(..., "landmark_id_exhausted")`；断言 map generation 增加、新 ID 从 0 附近重新分配、当前点 ID 唯一且属于新 host generation。生产分配循环跳过 `INT64_MAX`，正常 reset 仍保持 ID 单调，只有耗尽后的新 map generation 允许数字复用。`test_lio_reset_export.cpp` 的 C session restart 用例设置旧 map generation=20 和在途 claim，再输入 `sequence=1,generation=1`；断言 `c_sequence_restarts=1`、retry/payload/C 高水位重置、旧 claim 失活而 LIO history 保留，旧 claim completion 不删除新 payload，后续 sequence=2 不重复计为重启。`FactorSnapshot` 现携带并核对 `lio_generation/T_w_i/T_i_c`，C-only Release 3/3 通过。

## Issue I-3: 补齐规则型合成测试矩阵
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: None
- **Discovered By**: Review R1 / P-R1-03
- **Description**:
  - 实现存在防护不等于验收通过。补齐 R1 指出的直接断言，不降低任何门限；若测试暴露缺陷则最小修复。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-3, AC-5, AC-7
- **Test Requirements**:
  - `rule` TR-I-3.1（TR-1.1）: 对非单位 bearing 的 `rho<=0`、NaN/Inf、`bearing.z<=0` 和非正/非有限 z 的每个新增入口直接断言拒绝；合法斜射线数值对照保持通过。
  - `rule` TR-I-3.2（TR-2.2）: 同一已知 host/current stamp、`T_wi/T_ic` 下，C 与 D/exporter 的 camera/IMU 方向及世界点数值在同一容差内一致；同时验证外参变化不被旧 retry 混用。
  - `rule` TR-I-3.3（TR-3.1）: 保持像素与观测不变，将合成 LIO 平移和米制深度按同一尺度改变，验证 rho/z/世界点按米制缩放而投影像素不变；并验证 host/current 投影的已知数值。
  - `rule` TR-I-3.4（TR-3.2）: 在干净默认配置下构造/运行既有 pipeline，断言未启用米制模式时 pose/depth callback 不被调用；米制模式 pose 缺失时不发布有效因子，恢复后可继续产生新 host/观测。
  - `rule` TR-I-3.5（TR-4.2）: 直接构造缺失/空金字塔、过期 host、不足基线和不可见点，逐项验证显式拒绝原因或排除行为，且恢复后 generation 单调递增。
  - `rule` TR-I-3.6（TR-5.2）: 对已知位姿/外参/bearing/z 的导出消息逐项断言 `point_w`、`ray_camera`、`host_stamp`、`depth`、当前 uv、generation 和 source，而不只检查 point_w。
- **Completion Evidence (2026-12-12)**:
  - TR-I-3.1：`ReprojectionFactorTest.RejectsInvalidRayAndInverseDepthAtEveryEntry` 对直接几何入口和 gate/linearize 入口分别覆盖 rho=0/-1/NaN/Inf、零/NaN/光学 z<=0 bearing；合法斜射线由既有数值 fixture 保留。
  - TR-I-3.2/3.6：`testCHostRayMessageContract` 使用非单位 `T_wi_host/T_wi_current/T_ic` 与斜 bearing，先以手算 `p_c/p_i/p_w/uv/ray` 固定数值，再逐条对照 C 几何、D `reproject` 和实际 `VisualFactor` 的 `point_w/ray_camera/host_stamp/stamp/depth/depth_variance/depth_stamp/depth_host_stamp/depth_source/weight/variance/point_id/uv`，并检查 factor 的 sequence/source/kind/stamp/K/T_wi/T_ic。消息无 map/LIO generation 字段，generation 由 snapshot/retry/claim 测试断言；`testRetryKeepsSnapshotExtrinsicAndGeneration` 验证旧外参/generation 不被 retry 混用、外参改变后新 payload 使用新值。
  - TR-I-3.3：`SynchronizedMetricScaleLeavesPixelsInvariant` 在 scale=0.5/2/7.5 同步缩放 LIO 平移与 `rho∝1/scale`，断言 uv 差为 0、camera point norm 与 z 按 scale 改变。**R2/P-R2-02 认定该直接几何测试不足以单独关闭串联要求；最终真实前端→exporter→ROS 消息证据见 I-7。**
  - TR-I-3.4：`MetricPipelineTest.DefaultModeNeverCallsMetricCallbacks` 断言默认模式 pose/depth 调用均为 0；`MissingPoseBlocksFactorsAndRecoveryPublishes` 用真实 pipeline 断言无 pose 时 depth=0、snapshot 为空，恢复并输入与位姿一致的图像后 depth>0、snapshot 非空且 `lio_generation/map generation` 正确。
  - TR-I-3.5：`InvalidExpiredBaselineAndInvisibleHostsAreExcluded` 的逐项断言见 Task 4/TR-4.2。最终 C 13/13、C-only Release exporter 3/3。

## Issue I-4: 更正实验证据口径与二进制可比性
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: None
- **Discovered By**: Review R1 / P-R1-04
- **Description**:
  - `tasks.md` 将 `[cmf]` depth hit 写成 112094/13901，和 `tracking_continuity.json`、逐观测 CSV、exporter 汇总均不一致；需按阶段和过滤条件重算。
  - A/B manifest 记录的 LIO 节点哈希为 `bfd4cf…`，而 `metric52full` `/proc` 核验为 `95840d…`。不得声称 A/B 与完整 run 使用同一 LIO 二进制；A/B 两组自身的节点/exporter 一致性需独立核对。
- **Acceptance Criteria Addressed**: AC-7
- **Test Requirements**:
  - `rule` TR-I-4.1: 从原始日志/CSV 重算并分别记录 `[cmf]` 选点查询、逐观测深度、exporter export 汇总的 hit/miss/valid/no_hit；每个数字注明来源、阶段和过滤条件，JSON 与 tasks/README 一致。
  - `rule` TR-I-4.2: 核对 `ab55off/ab56on` 的 manifest、runtime_exporter 和可用 `/proc`/ELF 证据，列出 LIO/exporter/adapter 哈希；明确 A/B 内部是否只改变 `lio_metric`，以及它们与 `metric52full` 的版本差异。撤回无依据的“同一已验证二进制”表述。
- **Completion Evidence (2026-12-12)**:
  - TR-I-4.1：已将正确口径写入本文件“最终完整 run”与 `metric52full/tracking_continuity.json`。分析脚本新增 `depth_query_total=254401`、`depth_hit_total=77544`、`depth_miss_total=176857` 和 `depth_scope`，并从原始 external CSV 重算 `queries=254401,valid=77648,no_projection_hit=176753,ok=77648,z>30m=104`；JSON 明确这些是建 host 阶段查询，不是 export observations。**R2/P-R2-03 进一步精确：hit 在范围门后、光度参考评分前计数，raw valid−z>30=hit，未解释差额 0；最终表述以 I-8 为准。**627 snapshots 的 `observations=122260/depth_hit=107331/depth_miss=14929/depth_inconsistent=30388` 来自 `continuity_analysis.json`/exporter 汇总；`landmarks.csv` 152,648 行保持“D 深度增强前 C snapshot”定义。早先 112094/13901 不再作为任何阶段结果使用。
  - TR-I-4.2：`ab55off/ab56on` 的 `runtime_exporter.txt` 均记录 exporter `8b30b355…7357`、adapter `ea025363…e7a6`；manifest 除 `vc_lio_metric_requested/depth_lio_metric_effective`、tag/domain/输出路径外无其他参数差异，故 A/B 内部 exporter/adapter 一致、唯一显式算法变量为 `lio_metric`。两者 manifest 的 LIO 行都是默认 `overlay/fl2_lio_node` 候选 `bfd4cfb5…2581`，但脚本实际选择 `overlay_portable`，且无 `/proc`/runtime 哈希，实际 LIO 二进制未证实。已在 `ab55_ab56_comparison.json.binary_provenance` 和本文件明确：不得把 `bfd4cf…` 当实际进程哈希，不得声称 A/B 与 `metric52full` 的 `/proc` LIO `95840de2…abb4` 相同。R1 后 C/exporter 又有修改，A/B 也不等同于 `metric57final` 的 exporter；该 run 当时为 `e4919fb7…adc2b`，R2 后仅新增 test-only 访问器，最终磁盘 exporter 为 `89c1ebc7…71f0`（运行中的 57final 不因此改变）。

## Issue I-5: 补记同 run PCD 容量与载荷上限
- **Status**: `completed`
- **Priority**: low
- **Depends On**: None
- **Discovered By**: Review R1 / P-R1-05
- **Description**:
  - `pcd_validation.txt` 已有点数、stride、payload 和 hash，但缺 AC-6 要求的“容量上限”记录。对同一 PCD 离线补充核验，不复用其他 run，不重新回放。
- **Acceptance Criteria Addressed**: AC-6
- **Test Requirements**:
  - `rule` TR-I-5.1: 解析 PCD header 的 `POINTS`、`WIDTH/HEIGHT`、`SIZE/TYPE/COUNT`、`DATA`，记录声明点数、实际 payload、按 point_step 的容量/预期最大字节及是否精确匹配；追加到 `metric52full/pcd_validation.txt`，保持原 hash 不变。
  - **路径说明**：上述 `metric52full` 是 R1 针对旧 PCD 的原始整改对象，已由下方证据完成；最终代码的 Task 8 另核验同 run `metric57final` PCD，未复用旧 PCD。
- **Completion Evidence (2026-12-12)**: `metric52full/pcd_capacity_validation.json` 与 `pcd_validation.txt` 的 R1 段记录 `WIDTH=POINTS=2430404,HEIGHT=1,FIELDS=x y z rgb,SIZE=4 4 4 4,TYPE=F F F U,COUNT=1 1 1 1,DATA=binary,point_step=16`；声明容量/预期最大 payload 38,886,464 B = 实际 payload，file bytes=38,886,650，`width*height=POINTS`，XYZ finite 与 RGB nonblack 均为 2,430,404，SHA256 保持 `bfcbff2f94cb2c75b364861aedbd0e61bbfcf131a988e384115ef0df3fa1159f`。这里的“上限”仅指 PCD header 声明容量，不虚构传感器/体素的理论最大点数。最终 `metric57final` 另用通用、幂等参数版脚本独立核验，未复用或改写该旧 PCD。

## Issue I-6: R2 同链/重启测试必须使用真实同 key 与 claim epoch
- **Status**: `completed`
- **Priority**: high
- **Depends On**: I-1, I-2
- **Discovered By**: Review R2 / P-R2-01
- **Description**:
  - R1 新增连续 reset 与 C restart 用例中的旧 claim key 为 `{40,700}/{41,701}`，新 payload 为 `{40,701}`，旧 completion 实际不可能匹配新 payload，因此所述隔离证明无效。
- **Acceptance Criteria Addressed**: AC-2, AC-5
- **Test Requirements**:
  - `rule` TR-I-6.1: 旧 claim 必须从真实 snapshot retry 队列取得精确 key；reset/restart 后以完全相同 `{stamp,sequence}` 输入新代际 payload，断言 queue generation 改变、新 payload 存活，再投递旧 claim 的迟到 terminal completion，新 payload 与新 claim 均不得被删除/失活。
  - `rule` TR-I-6.2: C restart 用例必须真实触发 sequence+map generation 同时回退；新会话恢复到与旧 claim 相同 sequence 后执行同 key 检查。
- **Completion Evidence (2026-12-12)**: 新增 test-only `payloadMatchesClaimForTest(key,generation)` 与 `claimFromBatch()`。连续 C reset×2→LIO reset 链现在由真实 `onSnapshot` 生成 `{40,700}` 旧 claim，LIO reset 后同 key、同 stamp/sequence 的新代际 snapshot 取得不同 queue generation；旧 completion 后 `payloadMatchesClaimForTest(new_claim)` 与 `isClaimActiveForTest(new_claim)` 均为 true。C restart 先让旧 seq=500/map=20 在途，再以 seq=1/map=1 同时回退触发 `c_sequence_restarts=1`，恢复 seq=2 后构造同 `{40,500}` 新代际 payload，旧 completion 同样不能删除新 payload。Release C-only `test_lio_reset_export` 通过。生产发布/完成逻辑未改，仅新增测试访问器。

## Issue I-7: 尺度测试必须穿过真实前端初始化与 exporter 消息
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: I-3
- **Discovered By**: Review R2 / P-R2-02
- **Description**:
  - 原 `SynchronizedMetricScaleLeavesPixelsInvariant` 只直接调用重投影函数并手工缩放 rho，不能证明 LIO 位姿/深度进入前端建点及实际导出消息的尺度一致性。
- **Acceptance Criteria Addressed**: AC-7
- **Test Requirements**:
  - `rule` TR-I-7.1: 对 scale=0.5/2/7.5 使用同一合成平面与同步缩放的 LIO 平移/深度/图像 warp，经过真实 `MetricFrontend` 深度回调、建点、跟踪和 snapshot；至少 12 个跨尺度公共 ID 比较 rho、uv、世界点。
  - `rule` TR-I-7.2: snapshot 经真实 exporter `processForTest`/history/代际/发布路径并由 ROS 订阅接收；检查实际 `VisualFactor` 的 point_w/ray/host_stamp/depth_source，验证 rho 反比缩放、世界点和 LIO 平移同比缩放、像素不变。
- **Completion Evidence (2026-12-12)**: `testMetricScaleInitializationAndExport` 用固定相机和 5s 平面对三尺度运行真实前端，首帧 >10 点且第二帧至少 12 条真实 observations；深度范围固定 `[0.4,80] m`，不随 scale 放宽。每尺度创建独立 exporter、输入两帧真实 LIO history，`processForTest=kPublished` 且实际 ROS 消息至少 12 条；无 scan 时保留 C `metric_rho_valid`，消息 source 为 `metric_stereo`、`depth_valid=false`，不断言不存在的 rho 字段。按基线 s0=0.5 的 relative=s/s0 比较公共 landmark：`rho≈rho0/relative`、`p_w≈relative*p_w0`（容差 2e-4 rho 相对值、0.03*relative m）、uv/msg u/v 差 <0.08 px，且每尺度公共 ID>=12。曾因 warp 平面固定 5 m 与深度 5s 不一致导致 0 inliers，已修正为同步 5s；未放宽算法门限。

## Issue I-8: 更正 cmf depth hit 的精确过滤阶段
- **Status**: `completed`
- **Priority**: low
- **Depends On**: I-4
- **Discovered By**: Review R2 / P-R2-03
- **Description**:
  - I-4/Post-R1 文案把 raw valid 与 cmf hit 的差额部分归因于后续参考/一致性过滤；源码显示 hit 在 `checkExternalMetricDepth` 后、光度参考评分前递增。
- **Acceptance Criteria Addressed**: AC-7
- **Test Requirements**:
  - `rule` TR-I-8.1: 更正 52full/57final JSON、tasks、README；从原始 external CSV 分别统计 no-hit、valid、z>30、z<0.4、非有限/不可解析，并验证 `valid-rejected == cmf_hits` 的未解释差额为 0。
- **Completion Evidence (2026-12-12)**: 分析器新增 `valid_z_under_0_4m/valid_z_nonfinite_or_unparsed/unexplained_valid_minus_cmf_hits` 和准确 `depth_scope`。57final：69,672 valid−81 z>30−0 其他=69,591 hits，未解释差额 0；52full：77,648−104=77,544，未解释差额 0。两 run 的 `depth_miss=dq-hit` 只表示未通过 external/范围门，不是最终建点数，也不包含后续 reference/export consistency 拒绝。

## Post-R1 最终完整回放：`CALIGN_metric57final`（2026-12-12）

- **版本与构建**：R1 后 C `FactorSnapshot`/ID 耗尽/host 筛选与 exporter C-session restart 均包含在本次构建。C 安装 `c_final` 的 `libsuper_livo_visual_c.so` SHA256 `68537d56a81b27a335470695b158e15552bcd4b06a4b062263232911aab3b164`；C-only `vfa_final` 为 **Release** 隔离构建（不是工作区原始全方案构建，不包含 A/B 目标），exporter `e4919fb7877caa9c583c2fcd81adb609cba40c04e8cb2672f8c98dbc9e2adc2b`、adapter `7d9163f9e3a26235cfe84e9c85358eb100adb698cc19be88154181682d600d91`。磁盘上的 portable LIO ELF 为 `95840de2af4551b676092d87ed83a0a40901cc634dc3c9c1f4dd200bcc31abb4`，与 `metric52full` 的 `/proc` 哈希相同；但 `metric57final` 结束后才记录哈希，**没有本次 `/proc/<pid>/exe` 证据，故只能称候选/实际路径 ELF 哈希，不能声称运行时已权威核验**。manifest 的默认 overlay `bfd4cf…` 行同样不是本次实际进程证明。
- **运行健康**：domain 158，同一 Retail bag 起点、`PLAY_SECONDS=300/RATE=0.5`、offset 0.1、`init_only`、rotation prior 100、`VC_LIO_METRIC=1`；完整 bag 自然播放，`play_rc=0`、`launch_wait_rc=0`，0 节点死亡、0 段错误、0 fatal、0 IMU loopback，`valid_for_parameter_comparison=true`。`final_overrides.yaml` 与 `metric52full` 的算法参数一致，仅输出路径及显式 `depth.lio_metric:true` 等清单差异；没有放宽 max age、匹配、内点或深度门限。
- **导出/applied**：594 个 export 行均为 published、均有观测；380 applied + 12 stale。published 首末 946685438.299665–946685572.799966，span 134.500 s、最大 gap 1.700 s；applied 按 host stamp 首末 946685438.799310–946685572.799966，span 134.001 s、最大 gap 1.900 s；两者 >3 s/>10 s 均为 0。前/中/后 published 213/191/190，applied 149/117/114。export 汇总 observations=119,591、depth_hit=107,264、depth_miss=12,327；这些是发布快照的观测口径，不与建 host 的 `[cmf]` 查询混用。详见 `continuity_analysis.json`。
- **跟踪/深度**：630 个 `[cmf]` 帧，594 帧 `ok>0`，pool=0 为 0、cand=0 仅 1，最长连续 track-fail 约 0.200 s；new points=19,925。325 个建 host 帧 `dq=233,982/dhit=69,591/dq-dhit=164,391`；external CSV 原始查询 233,982，valid=69,672、no_projection_hit=164,310、z>30m=81；`69,672-81=69,591`，z<0.4/非有限/不可解析均为 0，未解释差额为 0。`dhit` 是范围门后、光度参考评分前的计数，不含后续 reference/export consistency 拒绝。map generation 1/2/3 为 559/41/30 帧，后两次均为 `persistent_visual_tracking_failure` 重建，首次恢复跟踪约 0.100 s。nodes.log 另有 3 次 image queue-drop（qsize 34/39/41），未造成 >3 s 导出/applied 断档，但不得写成“零丢帧”。`run_summary.json` 的 C tracking 汇总仍为 0，是其未解析当前 `[cmf]` 格式所致；跟踪结论来自 `analyze_metric_tracking.py` 生成的 `tracking_continuity.json`，不是该零值字段。
- **残差/轨迹边界**：380 accepted 的 before mean px 中位 3.813、p95 8.663、max 16.269，SSE after/before=0.9620；仅描述通过门控的非配对残差，不推断精度提升。post-visual 833 行、135.000 s、最大速度约 1.192 m/s、终点约 (-0.0223,0.0379,-0.0108) m；只作同 run 健康/连续性检查，不是 ATE、绝对精度或闭环证明。
- **同 run PCD**：`CALIGN_post_colored.pcd` 独立 binary reload 与 header 容量校验通过。POINTS=WIDTH=2,333,730、HEIGHT=1，x/y/z float + rgb uint、各 count=1、point_step=16；声明容量/实际 payload=37,339,680 B，file bytes=37,339,866；XYZ finite=2,333,730/2,333,730，RGB nonblack=2,333,730/2,333,730；xyz 范围约 [-39.9652,-90.3354,-4.5392] 至 [56.2695,26.1445,17.1572]。SHA256 `5a20f63ebee950718d3ab7bbf32905074c3bf793a12d332d6f96fe7b70d24f7c`。证据：`pcd_validation.txt`、`pcd_capacity_validation.json`。
- **无效诊断 run**：`CALIGN_metric56final` 误用 Debug 隔离构建（C 源未优化）并把 C 安装前缀误传给 `visual_c_overlay`（该参数应为 YAML 文件），导致严重队列积压、0 published、16 IMU loopback；虽进程未崩且生成 PCD，仍不是有效完整 LIVO 证据。它只保留为配置/性能诊断，不能替代 `metric57final`，也未覆盖任何旧 run。
