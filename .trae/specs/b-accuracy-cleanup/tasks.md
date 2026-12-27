# 方案 B 单 ESKF 精度收敛与清理 - 实施计划

## Task 1: 建立隔离回放与基线证据
- **Status**: `completed`
- **Completion Evidence**:
  - `experiments/scripts/paper_matrix/run_b_isolated.sh` 支持 CPU 亲和性、独立 domain、smoke/full、INJECT/DEBUG/RECORD/GDB 与本任务进程组回收；meta 记录命令、git、CPU allowed list、liblio 实际映射和消息计数。
  - 两包均完成多次 smoke 和完整回放；full01 Retail 1302 条 B odom/1316 条 LIO odom、Bright 647/657，节点和录制均 rc=0。脚本无全局 pkill、全局锁或 `/dev/shm` 清理。
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 在持久目录新增本任务专用的隔离运行入口，支持 `CPUS`、`ROS_DOMAIN_ID`、`OUTROOT`、`RATE`、`SMOKE`、`INJECT`、`DEBUG` 和重复轮次。
  - 使用 `taskset` 约束节点、player、probe 与构建；只清理本任务记录的 PID/进程组，禁止全局 pkill、全局锁和删除 `/dev/shm`。
  - 记录 git 版本、配置覆盖、bag 路径/时长、CPU allowed list、进程 PSR、输入/输出计数与日志。
  - 在修改前完成一次当前版本的短 smoke（建议每包 15–20 s），确认输入、话题、标定与输出目录可用；完整基线只在必要时补跑，避免把时间浪费在已知有数学缺陷的版本上。
- **Acceptance Criteria Addressed**: AC-8, AC-5
- **Test Requirements**:
  - `rule` TR-1.1: 启动后 `/proc/<pid>/status` 的 `Cpus_allowed_list` 与指定集合一致，player/node 的 CPU 采样均落在该集合；meta.txt 含完整复现信息。
  - `rule` TR-1.2: 运行脚本和清理路径不含 `pkill -f`、全局 `ros_batch.lock` 或 `/dev/shm/fastrtps_*` 删除命令；即使中止，也只终止本任务子孙进程。
  - `rule` TR-1.3: 两包各完成至少一次 smoke，图像、LIO odom、body/world cloud 和彩色输出非空；若环境输入失败，记录可复现阻塞而不是伪造通过。
- **Notes**: 若 CPU 4–7 被其他高负载实验占用，选择实测空闲核并记录；不同轮次不强制相同核号，但同一对照内保持一致。

## Task 2: 建立可测试的视觉因子数学核心
- **Status**: `completed`
- **Completion Evidence**:
  - 新增 `visual_factor.hpp` 与 `test_visual_factor.cpp`，覆盖非零杆臂、非单位姿态、零杆臂及左右扰动转换。
  - 2026-12-05 ctest：`feature_geometry` 与 `visual_factor` 均通过（2/2，0.01 s）。
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 以当前宿主位姿和固定三维点为输入，统一实现相机投影、像素残差、宿主 `[δθ_body右, δp_world]` Jacobian、Huber/方差权重及退化方向信息缩放。
  - 显式处理 `T_wb`、`T_bc`、相机原点杠杆臂；不再复制相机左扰动块。
  - 提供独立的白化/信息往返和异步运动补偿函数，禁止把非对称 Jacobian 当 SPD 信息矩阵做 LLT。
  - 增加非零杆臂、非单位旋转、非对称 H、奇异/近退化几何和不同深度的单元测试；用有限差分验证。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-7
- **Test Requirements**:
  - `rule` TR-2.1: 至少 3 组位姿/外参下，2×6 投影 Jacobian 与中心有限差分的最大相对误差 ≤1e-5；零杆臂退化情形也通过。
  - `rule` TR-2.2: 对非对称 H 不执行 Cholesky；合法 SPD 信息矩阵经 `LLT(L)`、`A=Lᵀ` 后满足 `AᵀA=H`，白化 `r_w=-L⁻¹b` 往返误差 ≤1e-10。
  - `rule` TR-2.3: 近奇异、深度非正、非有限值和超门限对应点返回无效，不产生 NaN 或注入。
- **Notes**: 数学实现优先复用现有 Eigen 类型；测试放在 B 包现有 CTest 体系中，不引入新测试框架。

## Task 3: 接入宿主同迭代视觉观测，移除第二估计器写回
- **Status**: `completed`
- **Completion Evidence**:
  - 宿主 `SuperLIO` 增加默认空的迭代内 6 维观测全局钩子，视觉 H/r 在 LiDAR 退化截断后累加；B 不再进行第二次 ESKF 更新。
  - 视觉快照携带图像时刻源位姿；首轮固定源-当前相对运动，后续迭代通过完整 6×6 变换联动（含平移-旋转杆臂项）。有限差分测试覆盖该映射并通过。
  - Retail/Bright smoke 均有大多数有效帧注入；信息上限使用观测方差、锚点龄期、Huber、协方差比例与绝对噪声地板。完整结果见最终 Task 7 证据。
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 在 Super-LIO 的 LiDAR 观测 lambda 中增加默认空的迭代级外部 6 维观测钩子，使视觉 H/r 与 LiDAR H/r 在同一次 `UpdateObserve` 中相加，并保留退化截断对总信息的正确处理顺序。
  - B app 负责将宿主当前 `KFState`、时间和退化快照传给视觉因子提供器；删除旧 `ExternalObserve()` 二次独立更新和固定 `H6/r` 回调。
  - 视觉工作线程只维护特征、锚点、关键帧及最新有效因子快照，不修改宿主状态；单槽更新带时间戳和序列号，过期/被覆盖/接受/拒绝均有明确诊断。
  - 视觉信息上限改为相对宿主当前协方差和绝对噪声地板的可解释约束，保留退化方向高参与度；移除 B 自己的速度/零偏/重力限幅对宿主的影响。
- **Acceptance Criteria Addressed**: AC-1, AC-3, AC-7
- **Test Requirements**:
  - `rule` TR-3.1: 宿主每次迭代调用视觉提供器时输入为当前 `kf_state.pose`；同一视觉因子在不同位姿下重算出的 r/J 不同，不再使用捕获的固定 r。
  - `rule` TR-3.2: 纯 LIO 或无有效视觉因子时，新增钩子返回零 H/r，Super-LIO 原输出路径不变；B 不再调用第二次 `UpdateObserve`。
  - `rule` TR-3.3: 有效帧的接受、过期、覆盖、无锚点、外点和奇异计数可从最终摘要取得；两包 smoke 中无维度错误、NaN 或连续拒绝。
  - `rubric` TR-3.4: 视觉参与度；1=名义开启但几乎全被拒绝或无信息，3=少量帧有效，5=多数有效跟踪帧产生可观测且受噪声/退化控制的信息；阈值 >=4，以有效帧比例、H 范数和分段修正量为证据。

## Task 4: 精简特征/地图/轨迹生命周期并统一输出
- **Status**: `completed`
- **Completion Evidence**:
  - KF 淘汰不再按 `feature_ids` 无条件删除存活轨迹；针孔归一化视差接入 `constraintTracks` 与三角化；三角化增加深度和全观测重投影 RMS 门限，参数已从 YAML 实际读取。
  - `J_f` 零空间按 SVD 数值秩投影，rank=0 不投影；`test_feature_geometry` 覆盖 KF 淘汰与标定视差。
  - 第二估计器、地图延迟提交与约束桥接已从主流程/编译移除；odom、path、着色和因子源位姿统一来自宿主同一位姿轨迹。宿主重复 `onDenseCloud` 调用已删除。
- **Priority**: high
- **Depends On**: Task 2, Task 3
- **Description**:
  - 修复关键帧淘汰误删存活轨迹、MSCKF 数值秩无条件删 3 列、未按内参归一化视差和三角化外点检查不足。
  - 锚点关联增加跨 ID 多帧/深度/重投影一致性验证；锚点噪声随关联距离、深度和龄期增长，禁止把像素邻近的不同物理点直接长期继承。
  - 删除独立 IMU 传播、30 维协方差、b_own 缓存、own/LIO 残差拼接和重复速度守卫；odom/path/着色统一查询宿主同一位姿源。
  - 地图点云按各自时间戳处理或只消费宿主已经融合的世界点，删除“所有历史云覆盖成同一最新位姿”的伪延迟提交；避免本地追加云与宿主 world cloud 无界重复累积。
  - 评估并移除默认关闭且已证伪的旋转后处理在主流程中的分支；保留独立源文件不强制作为本轮 API，但不得继续占用运行路径。
- **Acceptance Criteria Addressed**: AC-1, AC-6, AC-7
- **Test Requirements**:
  - `rule` TR-4.1: 淘汰最旧 KF 后，仍被当前帧或新 KF 引用的轨迹及其观测不被删除；有对应回归测试或确定性场景检查。
  - `rule` TR-4.2: 秩 1/2/3 的 `J_f` 只投影实际数值秩；归一化视线使用 `K⁻¹`，非有限/负深度/高重投影误差三角化结果被拒绝。
  - `rule` TR-4.3: 代码主流程不存在 `own_pose_cache_`、双位姿拼接和 `T_wl_updated` 第二状态；彩色投影与世界点变换使用同一时刻、同一轨迹源。
  - `rule` TR-4.4: 地图/特征/锚点容器均有明确上限和淘汰条件；不同 `body_stamp` 的点云不会被统一赋予同一个图像帧位姿。
- **Notes**: 地图锚定染色 `color.photo_map_anchor` 可保留为独立增强，但它不得反向修改 ESKF 或制造第二条定位轨迹。

## Task 5: 统一 debug 开关并清理过度诊断
- **Status**: `completed`
- **Completion Evidence**:
  - `debug.enable` 总闸门 + `debug.perf/frames/observations/pose_csv` 已接入；E2 位姿/观测 CSV 分别由 `pose_csv`/`observations` 控制，关闭总开关不创建。
  - `[视觉因子]` 仅 DEBUG=1 输出；默认视觉逐帧日志和 PROBE 受 `debug.frames/perf` 控制。清理了已失效的第二估计器、速度/守卫/调度器配置和大段过时结论。
  - 隔离脚本的 `timing` 由 DEBUG 控制，不再强制高频计时。
- **Priority**: medium
- **Depends On**: Task 3, Task 4
- **Description**:
  - 增加 `debug.enable` 总开关及 `debug.perf`、`debug.frames`、`debug.observations`、`debug.pose_csv` 等必要子项；子项仅在总开关开启时生效。
  - 将 `PROBE-*`、逐帧视觉/传播/先验/own 残差日志、E2 位姿/观测文件、旋转 CSV 和仅为统计服务的全量计算归入对应 debug 项。
  - 默认保留启动/标定/参数摘要、警告、错误、注入与着色最终统计；正式 PCD 和 odom 输出不属于调试文件。
  - 清理已失效参数、重复注释和不再读取的配置项；保留参数兼容读取时，对废弃项只在 debug 启动摘要中提示，避免静默改变行为。
  - 将 paper 跑批脚本的强制 `timing:=true` 改为由 `DEBUG=1` 控制，正式验证默认关闭高频计时。
- **Acceptance Criteria Addressed**: AC-4, AC-8
- **Test Requirements**:
  - `rule` TR-5.1: 默认配置启动后，除标准日志和正式结果外不创建 E2/CSV/调试转储；源码中每个高频诊断出口均受 debug 条件控制。
  - `rule` TR-5.2: `debug.enable:=true` 且相应子项开启时，至少产生对应一类日志或转储；关闭总开关后即使子项为 true 也不产生。
  - `rule` TR-5.3: 默认运行的 `[PROBE-`、`[传播]`、`[先验]`、`[own残差]` 出现次数为 0，警告/错误仍按条件输出。

## Task 6: Release 构建、单元测试与短序列回归
- **Status**: `completed`
- **Completion Evidence**:
  - 直接 CMake Release + `taskset -c 4,5`、`--parallel 2` 构建成功；B 包统一 C++20，并导出 `cxx_std_20`，修复了与 C++20 liblio 混用时初始化 terminate 的 ABI/标准不一致问题。
  - `ctest`：`feature_geometry`、`visual_factor` 2/2 通过；Bright/Retail smoke 均正常退出、odom 与 PCD 非空，视觉 H/r 实际进入宿主迭代。
- **Priority**: high
- **Depends On**: Task 1, Task 5
- **Description**:
  - 在指定 CPU 集合上限任务并行重建 Super-LIO 子 workspace 和根 workspace；处理编译/链接/安装问题。
  - 运行数学与生命周期测试，随后进行两包短 smoke，检查参数真实生效、因子接入、耗时、轨迹与 PCD。
  - 若 smoke 暴露系统性问题，回到对应任务修复；不得用放宽门限/增加步长裁剪掩盖符号或坐标错误。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-4, AC-8
- **Test Requirements**:
  - `rule` TR-6.1: 两个 workspace 均 Release 编译成功，新增测试 100% 通过；构建日志记录 `taskset`、`MAKEFLAGS=-j2` 和并行 worker=1。
  - `rule` TR-6.2: 两包 smoke 均有非零视觉有效帧与实际 ESKF 信息贡献，odom/PCD 正常；无新增崩溃、死锁、NaN 或大规模时间空洞。
  - `rubric` TR-6.3: 代码与配置精简度；1=仍保留多套状态和大量默认噪声，3=主链路唯一但残留较多死代码，5=主链路清晰、调试分层明确、废弃路径不再执行；阈值 >=4，以调用链和配置 diff 为证据。

## Task 7: 两包完整回放、重复一致性与出图验收
- **Status**: `completed_with_limitations`
- **Completion Evidence（full03/full04 为最终 LV 锚点版本）**:
  - 最终 LV 锚点版本 full03：Retail 1302 条 B odom、路径 66.804 m、闭环 0.030 m、PCD 8,431,154 点；Bright 647 条、路径 21.402 m、闭环 0.011 m、PCD 4,253,257 点。节点/播放/录制均 rc=0，无 NaN，CPU allowed list=4-7。
  - 纯 LIO 对照：Retail/Bright 闭环 0.031/0.014 m；视觉 ON−OFF 的 LIO 共同时间位置差均值 0.0091/0.0165 m、最大 0.0597/0.0488 m。视觉影响与重复跑差异同量级，不能据此宣称长期精度提升。
  - PCD 已用 Open3D 重新加载并生成俯视/侧视预览（各 run 目录 `pcd_preview.png`）：Retail 街道/立面、Bright 屏幕墙与室内结构可见；仍有稀疏飞点，未做照片级重影/绝对精度验收。
  - Retail 每次约 60 s 处均复现 3.0496 s 雷达输入断档，随后单帧跳变触发宿主 Trust 否决并在 5 帧内恢复；两轮位置一致，属于可复现输入/回放事件，不是视觉注入发散。
  - 最终版本重复跑 full03/full04：Retail B 轨迹平均差 0.0101 m、p90 0.0213、max 0.0325；Bright 平均 0.0305 m、p90 0.0594、max 0.0829。重复性满足“无发散/无系统性跳变”的工程检查，但未达到可分辨毫米级视觉增益的稳定性。
  - 限制：未使用真值计算 ATE；未完成三个视角的照片级出图评分，TR-7.3/7.4 不判为完全通过。
- **Priority**: high
- **Depends On**: Task 6
- **Description**:
  - 对 Retail_Street、Bright_Screen_Wall 各执行至少两次 B 视觉 ON，以及 B 视觉 OFF（或纯 LIO）同包对照；使用固定配置和隔离域名，记录每轮核号与耗时。
  - 汇总 odom 行数/频率、轨迹长度、起终点差、最近起点闭环指标、帧间跳变、B−LIO 分段差、视觉接受/外点/信息量和 p50/p95/max 耗时。
  - 保存最终彩色 PCD、渲染代表视角和必要的局部墙厚/重投影统计；检查场景完整性、错色、重影和缺帧。
  - 若重复跑差异大于阈值，先区分 DDS/回放非确定性与算法不稳定，再决定是否需要第三轮或固定速率/增大播放缓冲；不得挑选单次最优结果作为结论。
- **Acceptance Criteria Addressed**: AC-5, AC-6, AC-7, AC-8
- **Test Requirements**:
  - `rule` TR-7.1: 每轮满足 AC-5 的 odom 覆盖、无 NaN/发散、轨迹长度和重复性阈值；所有指标由保存的 TUM/日志自动计算，不只人工看终端。
  - `rule` TR-7.2: 每轮 PCD 非空且可重新加载，点数与日志一致；代表视角渲染文件和指标路径写入证据。
  - `rubric` TR-7.3: 出图质量按 AC-6 的 1–5 锚点评分且 >=4，至少检查起点、主要通道/墙面、终点/回环区域三类视角。
  - `rubric` TR-7.4: 长期精度方向与计算代价按 AC-7 评分且 >=4；必须引用分段差值、重复符号和耗时分布，不能仅凭闭环误差单值。

## Task 8: 最终清理、复现说明与交付汇总
- **Status**: `completed`
- **Completion Evidence**:
  - `solution_b_tight_coupled/README.md` 已更新为单 ESKF 数据流、C++20、debug 开关、隔离回放命令、最终实测数字与“未证明 ATE 提升”的边界。
  - 失效的 YAML 先验/守卫/调度器参数已清理；旧 UnifiedEstimator/MapCommitScheduler/ConstraintBridge 不参与编译和主流程（磁盘文件保留，未强行删除）。
  - 未在工作区留下测试 bag 副本、PCD 副本或本轮 `__pycache__`；验证 PCD/预览均位于 `/home/ywj/slam_data/b_accuracy` 的 run 目录。未创建 git commit。
- **Priority**: medium
- **Depends On**: Task 7
- **Description**:
  - 清理仅用于本轮排查的临时文件和无效配置，保留可复现脚本、测试、正式参数和评测摘要。
  - 更新 B README 中已失效的“双状态、own 轨迹、默认强制 timing、旧注入步骤”描述；文档只记录当前实现与已验证结论，不把推断写成实测。
  - 汇总代码改动、验证环境、两轮/多轮结果、未解决限制及“无真值不能证明绝对无偏”的边界。
- **Acceptance Criteria Addressed**: AC-1, AC-4, AC-5, AC-8
- **Test Requirements**:
  - `rule` TR-8.1: 工作区没有本轮临时转储、core 文件或测试 bag 副本；保留的脚本不含本机其他实验 PID 或硬编码临时 domain 冲突。
  - `rule` TR-8.2: README 的状态流、参数名、调试开关和运行命令与代码一致；按文档命令可找到对应配置和输出。
  - `rule` TR-8.3: 最终报告中的每项精度/出图结论均可追溯到 tasks.md 的 Completion Evidence 或独立评测产物。

## Task 9: 建立 D split 完整序列精度基线与同轮彩色 PCD
- **Status**: `completed_with_limitations`
- **Priority**: high
- **Depends On**: Task 7, Task 8
- **Description**:
  - 暂停以耗时为目标的改动；冻结本轮精度实验的源码/ELF/配置哈希，保留 2026-12-11 已完成的等价 MSCKF 工程优化但不把它当作精度收益。
  - 使用 D split 主线，从 0 起点完整回放 Retail_Street 与 Bright_Screen_Wall；Bright 必须使用 1280×1024 全分辨率 `solution_d_fastlivo2/config/bright_visual_b.yaml`，Retail 使用匹配的 640×512 内参。
  - 每包至少完成一个视觉 ON 与一个 OFF/纯 LIO 同配置对照；完整序列结束后保存 pre/post 轨迹、因子 CSV、日志和运行元数据。
  - 显式启用 body cloud 着色与最终整图保存，`pcd.max_points` 高于预期完整点数、`pcd.save_interval_frames=0`、周期保存关闭；等待 PCD 大小/mtime 稳定后再结束收集。
  - 建立 PCD 自动验收：头部字段、`header + 16×POINTS` 载荷长度、重新加载点数、NaN/Inf、RGB 非零比例、点数未触顶，并生成起点/主通道或墙面/终点三类视角。
- **Acceptance Criteria Addressed**: AC-5, AC-6, AC-8, AC-9
- **Test Requirements**:
  - `rule` TR-9.1: 两包均从 0 起点完整结束，odom 覆盖、轨迹长度、闭环/起终点差和无 NaN 由 TUM/日志自动计算；短窗不得标为完整基线。
  - `rule` TR-9.2: 每个用于精度汇报的 ON run 都有同 run 最终完整 XYZRGB PCD；重新加载点数等于 header POINTS，载荷长度一致，无异常非有限坐标，未出现容量截断警告。
  - `rubric` TR-9.3: 点云可判读性；scale 1-5；1=大段缺失/不可辨认，3=主体完整但明显重影/错色，5=场景完整且主要几何/颜色稳定；阈值 >=4 才支持“出图改善”，否则只记录问题并继续修复。
- **Notes**: 旧原生 full03 PCD 已核验：Retail 8,431,154 点、Bright 4,253,257 点，均可完整加载且全部有颜色；它们只作旧基准，不替代 D split 新 PCD。
- **Completion Evidence（2026-12-11 第二轮）**:
  - 有效完整 ON：Retail `retail_d_b_gfix_r3_c12` 1350 条、`retail_d_b_gfix_r4_c12_diag` 1351 条；Bright `bright_d_b_gfix_r1_c12_diag` 638 条、`bright_d_b_gfix_r2_c12_diag` 635 条。均无发散，max gap 分别 0.200/0.101/0.500/0.400 s。
  - 有效 OFF：Retail `retail_d_lio_only_gfix_r3_c12` 1341 条、max gap 0.300 s；Bright `bright_d_lio_only_gfix_r1_c12` 648 条、max gap 0.200 s。早期 `retail_d_lio_only_gfix_r1_c12` 1226 条和并发中止的 r2 不作完整对照。
  - 同轮完整 PCD 均通过 header+16×POINTS 长度与 Open3D 重新加载：Retail r3 18,192,410 点、r4 18,086,676 点；Bright r1 8,746,280 点、r2 8,750,269 点。全部有颜色、无 NaN/Inf、未触 20,000,000 上限；各 run `pcd_views/three_views.jpg` 与 `top_xy.png` 已生成。
  - 限制：回放跨轮仍有非确定性，Bright 两轮 ON 的共同时间 SE(3) 对齐形状差均值 46.95 mm，不能满足“重复散布小于视觉效应”的精度验收；PCD 完整可判读不等于精度提升。

## Task 10: 用逐帧证据定位视觉修正失效或错误的环节
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 9
- **Description**:
  - 统计因子时间差、图像位姿查找、有效观测、重投影残差、H/b、先验协方差、信息缩放、dx、实际提交、迭代前后同点残差及拒绝原因；区分传输/查找失败、关联错误、先验压制、状态提交抵消和可观测性不足。
  - 按健康段/几何弱段/快速运动段/输入断档分段，比较视觉修正方向与后续 B−LIO 轨迹差；检查修正是否持续抵消误差，而非只看全程均值。
  - 审查固定 LiDAR 世界锚点与 LIO 地图同源、MSCKF 仅进入质量统计而未注入的问题；若实验支持，明确需要独立视觉几何约束还是改进锚点误差模型。
  - 对先验膨胀/信息比只做不提交状态的 evaluate-only 敏感性诊断，不作为默认参数或精度提升证据；禁止单纯放宽 dt、放大权重或复现已经证伪的一阶延迟补偿。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-5, AC-7
- **Test Requirements**:
  - `rule` TR-10.1: 每个假设都有可复现的 CSV/日志统计或有限差分/单元测试支持；事实与假设分开记录，至少排除一个非瓶颈环节。
  - `rule` TR-10.2: 明确视觉 H/b、P0、信息缩放、dx、applied dx 与同点残差变化的口径；不得把视觉 H 范数误写成 LiDAR H 范数，也不得把跨轮轨迹差当作 ATE。
  - `rubric` TR-10.3: 根因收敛度；scale 1-5；1=仍凭全局均值猜原因，3=定位到可疑环节但缺少分段因果证据，5=能指出具体数据流/公式/状态提交问题并用最小实验证伪或确认；阈值 >=4 才进入算法修改。
- **Notes**: 2026-12-11 完整序列证据：Retail gfix ON `retail_d_b_gfix_r3_c12` 1350 条、max gap 0.200 s、max step 0.114 m、完整 PCD 18,192,410 点；Bright ON `bright_d_b_gfix_r1_c12_diag` 638 条、max gap 0.500 s、完整 PCD 8,746,280 点，均重新加载且无 NaN/Inf。Bright OFF 648 条有效；Retail OFF `retail_d_lio_only_gfix_r1_c12` 仅 1226 条，不作完整对照。Retail 同 run pre/post 对官方 FL2 相对参考 RMSE 0.0374449/0.0374429 m，不能宣称 ATE 改善。
- **2026-12-11 根因排查**: 传输/图像位姿查找不是主要瓶颈（Bright 590 factors accepted、source/host 平均残差相关系数 0.958、p50 差 0.028 px）；`info_scale=1`、无 cap。Bright 老持久锚点 source=1 的 p50/p90 为 7.26/44.5 px，Huber p50=0.138；source=2/3 因新建关联门限均 <3 px，不能当作长期漂移校正有效的证据。大残差分布于 1394 个 ID，top20 ID 仅占 >30 px 观测的 15.6%，不支持“少数坏 ID”。全局共享外参拟合 18,000 点仅使均值 14.321→14.305 px，不支持共同外参偏差。每帧自由 6DoF 拟合后老锚点 p50 仍约 5.11 px，说明锚点集合内部不一致，不能简单归因于 LIO 先验过强。
- **先验敏感性**: Bright evaluate-only `bright_d_b_gfix_eval_prior100` 将位姿先验膨胀 100 倍，dp p50=1.66 mm、mean=2.05 mm（默认 mean≈0.079 mm），同点残差总 SSE 仅降 1.68%（默认约 0.04%）；不提交状态、不是精度收益证据。位置法方程复算与完整 dx 的差异还需完整 6×6 协方差/耦合解释，不能只用对角 P0 推断。
- **独立视觉几何**: 仅用历史观测 DLT + 当前帧留出的离线审计中，1554 个可评估轨迹有 340 个（21.9%）通过严格门限；部分拟合 RMS<1 px。现有 `recover_isolated_anchors` 35 s A/B 产生 263 条 source=4，但轨迹变化与重复跑散布同量级，尚不能判为收益。
- **2026-12-12 续查（仅诊断，未改默认）**:
  - 35 s 同包 evaluate-only `eval_iter1_35s_r1`：219 个有效因子，`first_r_mean_abs_px→r_after_mean_px` 的帧比 P50 约 0.9985，`dx_pos` P50/P90 约 0.046/0.115 mm；`eval_iter3_35s_r1`：233 个因子，实际 2–3 轮，对应比值 P50 约 0.9987、dx 未增大。多轮重线性化未显示收益，不提升 `b_iterations` 默认值。注意 `r_same_before/after_sse` 只覆盖最后一次线性化到最终状态，不能当作初始→最终 SSE。
  - 全段 source=1 的 40,412 条观测中，按当前导出序列近似有 715 个 ID 至少连续 3 次 >12 px、413 个 ID 至少连续 3 次 >30 px；100/632 帧触发全局失配保护（占观测 6,083 条）。但年龄与误差 Pearson≈0.025，不支持全局锚点年龄降权；持续大残差也可能来自真实位姿误差，不能直接隔离。
  - 正在进行同 35 s evaluate-only 的 `sigma_anchor=0.01`、`prior100`、`sigma01+prior100` 敏感性对照；这些不提交状态、无同轮 PCD，只用于判断先验/锚点方差瓶颈，不能作为精度收益或默认参数证据。`b_prior_cov_inflation` 当前只膨胀求解用 6×6 块，转成真实修复前必须先明确完整 19×19 先验口径。
  - 已完成上述对照（`huber_eval_20261212.json`）：`sigma01` 有效因子 175、`prior100` 191、组合 112；组合 dx_pos P50/P90/max=3.396/7.627/49.809 mm，不能作为默认。确认当前没有逐点锚点协方差导出，5 cm 只是固定经验值；`prior100` 仅将 19×19 P0 的左上 6×6 乘 100，其余块与交叉协方差不变，不是完整位姿先验膨胀。
  - **权重口径定位**：旧默认 `reuse=false/recompute=false` 会把 B 端已计算的 Huber(1 px) 与宿主当前残差 Huber(3 px) 相乘，再乘外层 quality。35 s evaluate-only 同包、同保存 window bag：旧双次路径 219 因子、SSE 降 0.60%、dx_pos P50 0.046 mm；当前残差单次 Huber(3 px) 249 因子、SSE 降 1.90%、dx_pos P50 0.152 mm、max 0.717 mm。按 factor_stamp 配对 167 个共有因子，SSE 降幅 0.62%→2.09%；只复用 B 源 Huber(1 px) 的 paired 降幅约 0.86%。这支持“重复降权是近乎无效更新的一个机制”，但 SSE 下降不是轨迹精度证据。

## Task 11: 实施并验证一项有证据支持的精度修复
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 10
- **Description**:
  - 每轮只改变一个主要精度变量，优先修复已证实的坐标/符号/时间/协方差/状态提交或重复观测问题，不以削减特征、降低门限、减少匹配分支换表面指标。
  - 若启用 MSCKF 或新增视觉约束，先定义其观测时刻、扰动坐标、残差/Jacobian 符号、历史位姿边缘化和与 LV 锚点的互斥/去重关系；通过有限差分及重复观测去重测试后再接入。
  - 保留 OFF/evaluate-only 对照和失败安全回退；任何异常矩阵、非有限状态、超大门限步长或时间空洞均拒绝提交并计数。
  - 在独立 Release 工作区以低并行度构建，运行相关 CTest、Python parity 测试和短窗回归；记录修改前后源码/ELF 哈希。
- **2026-12-11 实验记录**:
  - 新增默认关闭的 `reproj.recover_unanchored_tracks`（source=5）：无持久锚点轨迹可用严格当前帧之前的历史观测 DLT 三角化，当前像素只做留出，不参与拟合；失败回退原路径。新增合成回归覆盖正常恢复、坏当前留出拒绝、默认关闭。B CTest `feature_geometry/visual_factor/anchor_mismatch` 3/3 通过。
  - 独立 Release 导出器 `adapter_unanchored` SHA `bdc566c9…`；Bright 35 s A/B 中 source=5 共 62 条、首帧误差 p50 2.41 px，但后续 source=1 误差 p50 7.54 px。ON 接受因子 284→332，同点 SSE 比 0.99890→0.99896，未见额外下降；轨迹差均值 18.1 mm，不能超过重复/调度噪声，未提升为默认。
  - `full_state_cross_coupling:=true` 单独 35 s 对照产生速度/零偏修正（速度 dx p50 0.254 mm/s、ba p50 1.01e-4 m/s²），但轨迹差达厘米至 16 cm，且回放覆盖不同；无精度收益证据，未改默认。
  - 结论：本轮没有通过 TR-11.3 的精度修复。保留可选实验代码和证据，不宣称已解决长期漂移；下一步需完整 6×6 先验协方差/H/b 诊断或可重复的直接输入链，避免继续在非确定性短窗上调参。
  - **2026-12-12 单次 Huber 实现与验证**：`compose.launch.py` 和 `fl2_lio_node.cpp` 曾临时将 `b_recompute_huber` 设为 true 完成全段 current 实验；该候选只使用宿主当前残差的一次 Huber，不再把旧 `obs.weight` 再乘一次。最终默认已恢复 false（见下方“最终默认决定”）。`b_reuse_source_huber` 保留 source 单次路径，runner 新增 `--b-huber-mode current|source|double`，旧双次路径可显式复现。`test_split_types` 增加“当前 Huber 不受源 weight 改变影响”断言并全量通过；`test_fl2_experiment_config.py` 8/8 通过。
  - **运行环境/覆盖修正**：发现直接 CMake 安装的诊断 workspace 可能因前缀链不完整而让 `ros2 launch` 选到旧 `fl2_lio_node`，runner 现显式前置指定 adapter/D 包的 AMENT/CMAKE/PATH/LD 路径；实际 `/proc exe` 与 ELF SHA 核对通过。此前 eval/ON 的保存哈希均指向 guard_diag 节点，不受中止 smoke 的旧 underlay 影响。新增轨迹覆盖审计：输入雷达帧数与 pre/post TUM 行数比较，默认低于 50% 标 `INCOMPLETE`，可用 `--min-traj-coverage-ratio 0` 关闭。
  - **无效轮次**：`bright_d_gfix_on_huber_recompute_35s_r1` 因并行 C 负载只处理 84 个导出帧、19 个 accepted，TUM 112 行且 15 个 gaps>0.5 s，PCD 1,115,862 点，已写 `INVALIDATED.txt`，不得用于权重比较；`bright_d_gfix_on_default_smoke_35s_r1` 在发现旧 underlay 后中止并标记无效。重跑 `..._recompute_r2_35s_r1` 与默认 `..._default_smoke_r2_35s_r1` 均完整覆盖。
  - **Bright 全段（65.7 s，1.0×，CPUS 2-13）**：current ON r1/r2 分别 561/612 accepted、629/649 TUM、max gap 0.50/0.20 s，dx_pos P50 0.159/0.184 mm、max 1.576/1.313 mm、无 limited；完整彩色 PCD 8,687,336/8,962,170 点，全部有限 XYZ、非黑 RGB。OFF r1/r3 为 376/650 TUM，r1 覆盖偏低；r3 max gap 0.20 s、path 21.885 m。ON r1/r2 path 21.774/21.765 m，起终点距离 14.27/13.97 mm，OFF r1/r3 15.03/15.35 mm。SE(3) 对齐共同时间形状差：ON−OFF r1 73.64/62.93 mm、r2 62.12/44.17 mm（分别对 OFF r1/r3），两次 ON repeat mean 28.40 mm；ON−OFF 不小于重复散布，且无真值，因此**没有精度改善证据**。详见 `huber_full_bright_20261212.json` 与各 run `pcd_views/`。
  - **Retail 全段（约 135 s）**：current ON r1/r2 为 827/1180 accepted、1317/1341 TUM、max gap 0.30/0.20 s，PCD 14,424,582/18,003,429 点；dx_pos max 2.00/1.14 mm。OFF r1/r2 为 1276/1247 TUM、max gap 0.40/0.50 s。SE(3) 形状差：ON repeat mean 6.08 mm、OFF repeat 10.52 mm；ON−OFF 各组合 mean 8.67–17.08 mm，与 OFF 自身重复同量级，不能宣称轨迹精度提升。对同一官方 FL2 相对参考（非真值、仅平移、SE3）RMSE：OFF r1/r2 42.51/44.54 mm，ON r1/r2 32.97/36.45 mm；此前旧 OFF r3 复算约 37.04 mm。这是两轮 ON 均低于本轮 OFF 的积极相对一致性信号，但无真值且回放覆盖不同，不能写成 ATE 改善。
  - **最终默认决定**：因 Bright 未通过 TR-11.3 且 Retail 信号不足以证明稳定收益，`current` **不设为默认**。节点与 launch 已恢复 `b_recompute_huber=false`（旧双次路径），runner 无显式选择时也为 `double`；`--b-huber-mode current|source|double` 保留候选复现。恢复后 Python 8/8、C++ split 全量测试再次通过。覆盖审计与 overlay ELF 顺序修复保留。四个 current 全段 PCD 的全量有限性/颜色结果见 `huber_pcd_validation_20261212.json`。误并行启动的 `bright_d_off_huber_current_r2` 与中止 smoke 均有 `INVALIDATED.txt`，未纳入比较。
  - **2026-12-12 锚点几何离线审计**：只读复用 `bright_d_b_gfix_r1_c12_diag` 与 `retail_d_b_gfix_r4_c12_diag` 的逐观测 CSV（完整 T_wc/像素/XYZ），当前行留出、此前最多 8 行拟合；结果在 `anchor_geometry_20261212/{bright_old,retail_old}`。Bright/Retail 分别评估 1520/4343 个轨迹末行；旧误差>12、fit_p80<4、fit_max<8、holdout<5 px 的候选为 127/205。**这些候选首次导出观测全部 source=2/3 且误差<5 px，大残差均为后来发展，不能称为“初始即坏的锚点”。** 加入最早观测的长窗口后，仅 56/127（Bright）与 151/205（Retail）同时满足早期重投影<5 px 和长窗口拟合门限；其余更像近期位姿/LIO 漂移吸收或历史不一致。CSV 缺少被硬门限拒绝的跟踪帧，因此这是筛查下界，不是精确 KeyframeManager 重放或 ATE 证据。
  - 基于上述分流新增**默认关闭**的 `reproj.refine_map_anchors` 候选：只允许 creation_source=2/3 的持久锚点、至少 12 px 当前偏差、严格 prior 历史拟合 + 当前 holdout、全保留历史门限，成功一次后 `map_refined` 禁止再次替换，source=6；不重置锚点建立时间。合成 `test_anchor_mismatch` 已覆盖错误初始深度精化、仅一次、默认不变、坏留出和早期不一致拒绝。独立 `anchor_refine_ws` 构建 exporter，不覆盖基线 adapter；是否进入真实 ON/全段由 evaluate-only 的 source=6 数量、SSE/dx 与后续轨迹证据决定。
  - **source=6 evaluate-only（不提交状态）**：35 s Bright 成功 25 ID，首次精化前后配对误差中位 7.17→2.04 px、同 run XYZ 位移中位 0.056 m；但整段 SSE 降幅 0.60%→0.42%，覆盖不同，不能据此判收益。全段 Bright `bright_d_eval_anchor6_{base,refine}_r1`：574→617 因子、23,024→25,881 首次观测，source=6 77 ID，dx_pos max 0.281 mm；同 factor_stamp 550 对的 SSE 降幅 0.434%→0.504%，仅弱改善。全段 Retail `retail_d_eval_anchor6_{base,refine}_r1`：575→1213 因子、59,401→123,940 首次观测，source=6 306 ID，dx_pos max 0.414 mm；总体 SSE 降幅 0.02970%→0.02942%，同 factor_stamp 524 对 0.0304%→0.0379%，方向不一致且参与集合变化大。结论：局部几何精化有效，但总体残差/覆盖收益未证实；跨 run feature_id 可能重编号，禁止用跨 run 同 ID XYZ 差作为锚点位移。只读审查未发现当前帧泄漏、迭代器或默认路径问题。仅批准一轮 Retail 真实 ON go/no-go，默认仍关闭。
  - **Retail anchor6 真实 ON r1（完整 135 s，1.0×，CPUS 2-13）**：`retail_d_on_anchor6_r1` VALID、覆盖 pass，1253 accepted、1349 TUM、max gap 0.20 s，dx_pos P50/P90/max=0.048/0.145/0.377 mm，无 limited；source=6 共 292 条观测。完整彩色 PCD 17,917,308 点、286.7 MB，全量读取 XYZ 有限、非黑 RGB 100%，`pcd_views` 已生成。官方 FL2 相对参考（非真值、仅平移 SE3）RMSE=37.21 mm，未优于 current ON r1/r2 的 32.97/36.45 mm，也未明显优于旧 OFF r3 约 37.04 mm；anchor6−OFF r1/r2 的 SE3 形状差 mean=8.39/13.73 mm，与 OFF repeat 10.52 mm 同量级。**Go/no-go 未通过：不做第二次 ON、不设默认。** 三个 B 测试 `anchor_mismatch/feature_geometry/visual_factor` 全部通过，Jacobian 最大误差约 8.9e-8。
  - **2026-12-13 实时因果 KNN 第一版**：新增默认关闭的 `color.online_knn_enable`，对当前新扫描点复用最近历史视角，Top-3 距离选择、RGB 中位数/两视角均值，少于 2 视角回退当前色；不回填旧地图、不包含全段 multiview/rank。B 4/4 测试、runner 9/9 配置测试通过。完整 Bright 同二进制、**均为 B 注入 ON、仅 KNN OFF/ON**，两轮 VALID 且 PCD 完整：KNN OFF 644 accepted/657 TUM/max gap 0.101 s/9,030,648 点；KNN ON 606/659/0.200 s/9,182,343 点，753 历史视角、5,219,124 点次融合、268 积压跳过。固定机位未见稳定文字改善且覆盖/时序有代价，因此**保持默认关闭，不宣称等价复刻离线 a70 或精度提升**。详见 `debug-bright-pcd-drift.md` 同日章节和 `/home/ywj/slam_data/output/b_online_knn_20261213/`。
  - **2026-12-13 Bright 模糊回退专项**：针对用户反馈旧 gfix r1/r2 明显更清晰，完成 8 个完整 Bright 回放及同固定机位 PCD 对比。排除 Huber 单因：double/δ3 与 δ1 均未恢复；只开旋转精修、只放宽硬门限至 60 px、或在 8 px 下只把 streak 改为 2 均不足。`60 px + streak2 + 旋转开` 两轮文字接近旧基线，`60 px + streak2 + 旋转关` 两轮中等改善；但组合 r2 有 0.50 s gap/513 accepted，且参数与轨迹分支/回放时序有交互，不能宣称唯一根因或 ATE 改善。当前 8 px/streak1 默认未改，旧组合仅保留为 Bright 展示候选。8 份新 PCD 全量读取通过（有限 XYZ、100% 非黑 RGB、长度一致），完整记录见 `debug-bright-pcd-drift.md` 文末和 `bright_blur_investigation_20261212/`。

- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-3, AC-7, AC-8
- **Test Requirements**:
  - `rule` TR-11.1: 新增/修改的数学路径有有限差分、符号、坐标变换或去重回归；相关测试 100% 通过，纯 LIO/OFF 路径输出语义不变。
  - `rule` TR-11.2: 短窗 A/B 使用同包、同起点、同窗口、同 rate、同标定和相同 CPU/ domain 隔离；每轮记录 accepted/rejected、H/b、dx/applied 与轨迹覆盖，无效轮次不得用于择优。
  - `rubric` TR-11.3: 修正有效性与方向一致性；scale 1-5；1=发散/错误放大，3=局部残差下降但轨迹方向不稳定，5=目标分段残差和轨迹误差方向一致改善且无新异常；阈值 >=4 才进入完整序列验收。

## Task 12: 完整序列重复验证、点云对比与精度结论
- **Status**: `completed_with_limitations`
- **Priority**: high
- **Depends On**: Task 11
- **Description**:
  - 对通过短窗验证的修复分别跑 Retail/Bright 完整序列，至少两次 ON，并保留同配置 OFF/LIO 与 Task 9 基线；不得只选最优一轮。
  - 比较共同时间轨迹差、闭环或起终点邻近指标、轨迹长度、分段漂移、重复跑散布和视觉 ON−OFF 差；无真值时明确不能给 ATE 排名。
  - 对每轮生成的完整彩色 PCD 做几何/颜色对比，重点检查起点、主通道/屏幕墙、终点或回环区域的重影、墙面厚度、错色、缺帧和离群点；必要时保存同视角并排图。
  - 更新 README/任务证据，给出“已提升/无显著提升/退化/证据不足”的分序列结论；下次汇报前先确认完整 PCD 链接和预览可访问。
- **Acceptance Criteria Addressed**: AC-5, AC-6, AC-7, AC-8, AC-9
- **Test Requirements**:
  - `rule` TR-12.1: 两次完整 ON 均满足覆盖与无发散要求，且每次都有同轮完整 PCD、重新加载 JSON 和三类视角；缺失任一项则精度结论标记为证据不足。
  - `rule` TR-12.2: 所有精度数字由保存的 TUM/CSV/PCD 自动计算，包含样本数、分段和重复轮次；禁止用跨 run 终点差、回放 rate 或逐位 parity 冒充绝对精度提升。
  - `rubric` TR-12.3: 相对基线的几何与轨迹改善；scale 1-5；1=明显退化，3=有改善但被重复跑噪声/点云变化淹没，5=目标场景改善超过重复跑噪声、方向一致且点云支持；阈值 >=4 才宣称“工程精度提升”，否则如实报告无显著提升。
- **Completion Evidence（2026-12-11）**:
  - **Retail：无显著平移精度提升证据。** 官方 FL2 仅作相对参考，独立 SE(3) 对齐后 post RMSE：OFF `retail_d_lio_only_gfix_r3_c12` 0.0370416 m；ON r3 0.0374428 m、r4 0.0377937 m。r4 pre/post 为 0.0374449/0.0374429 m。ON−OFF 原始共同时间差 mean 32.81 mm，但 SE(3) 对齐形状差 mean 6.39 mm；两次 ON 对齐重复差 mean 3.23 mm。没有真值，不给 ATE 排名。
  - **Bright：证据不足，不能宣称提升。** 无外部参考。r1 ON−OFF 对齐形状差 mean 11.40 mm；两次 ON 对齐重复差 mean 46.95 mm，重复散布大于 ON−OFF 差。起终点距离：OFF 8.65 mm、ON r1 14.32 mm、r2 19.92 mm；这些只是起终点邻近指标，不是闭环误差或精度排名。
  - **PCD/几何：两轮均完整可判读。** Retail 街道、店铺文字和起终点可辨认；Bright 屏幕、文字和地面可辨认。Bright 固定选区单平面代理的中央 90% 残差宽度：r1 68.15 mm、r2 71.76 mm，std 112.03/112.72 mm；包含真实场景深度，不是标定板厚度或精度真值。没有证据表明视觉带来几何改善。
  - 详细 JSON：`retail_on_off_r4_r3.json`、`retail_aligned_on_off.json`、`retail_on_repeat_aligned.json`、`bright_on_off_r1_aligned.json`、`bright_on_repeat_r1_r2.json`、各 run `post_vs_official.json` 与 `pcd_views/views.json`，均位于 `/home/ywj/slam_data/output/b_accuracy_focus_20261211/`。

## Task 13: 原生 FL2 与 B 的同机位差距归因（仅分析）
- **Status**: `completed_with_limitations`
- **Priority**: high
- **Description**: 按用户“先对比分析差在哪里”的要求，补齐原生 FL2 完整轨迹/raw 彩色 PCD，与当前 B 全段结果统一话题原点和固定虚拟相机；区分几何、取色、前端模型、图像预处理、输出口径和回放时序。本轮未改 B/FL2 算法或参数默认值。
- **Completion Evidence（2026-12-13）**:
  - 原生 r2 完整回放 660 LIO/659 VIO、覆盖约 99%，raw PCD `native_vio_bright_r2/all_raw_points.pcd` 9,210,630 点，XYZ 有限、非黑 RGB 100%；与 B 的 9,030,648 点在同一固定机位比较。原生 0.15 m 保存降采样版仅 12,711 点，未用于锐度比较。
  - 固定机位确认 native 文字/线条明显更集中；橙色选区法向 std 10.48 mm vs B 10.17 mm，不支持“墙面增厚/点数不足是主因”。
  - 共同时间原始位姿差（非 ATE）：native r2 VIO vs B post mean/p50/p90 平移 39.3/36.0/80.4 mm、旋转 0.393/0.387/0.586°；native 自身 r1/r2 差异约 15 mm、0.16–0.22°，跨 run 噪声必须保留。
  - 原生每帧约 216 个视觉地图点、8×8 光度块/四层直接更新；B 平均约 44 个 used 2D–3D 约束，pre→post 直接修正均值 0.061 mm/0.00052°，原生 post→vio 约 7.2–7.4 mm/0.17–0.19°。视觉模型、观测密度和取色位姿是首要差异。
  - B 恒 rectify、`image_undistort_enable` 未被读取，native Bright 用 raw+针孔；K/D 投影差全幅 P50/P90/max 3.43/7.36/10.22 px，是明确但次要的输入口径差。
  - 旧 VIO 仅取色全段只有 470 TUM、1.20 s gap、54 次 proxy-VIO update，不能作为该路线已被充分证伪的证据；需要同轨迹/同点云离线重染色或同条件完整在线对照。
  - 原生实际 ELF 来自 `guard_diag/ws`，不是 `--native-fl2-prefix` 主仓库独立二进制；VIO/IMU 源文本与主仓库一致，LIVMapper 仅诊断差异，不能称为未修改官方 release。
- **Next Gate**: 先做固定点云/轨迹的离线多源相机位姿重投影，再决定是否进行当前二进制、同覆盖的完整 VIO 仅取色；图像 raw/rectified 单变量随后。任何精度结论仍需同次完整 PCD、重复回放和无真值时的非 ATE 表述。详细证据见 `debug-bright-pcd-drift.md` 2026-12-13 原生对比节及 `/home/ywj/slam_data/output/b_fl2_native_compare_20261213/analysis_20261213/`。

## Task 14: 同 XYZ 多源相机位姿重染色与在线可接入性验证
- **Status**: `completed_with_negative_online_result`
- **Priority**: high
- **Completion Evidence（2026-12-13 下午）**:
  - `capture66_dvio_r1` 为 VALID，保存 446 帧完整 body_cloud、1024 万点；D LIO/VIO 642/615 TUM。新增受管录制开关和配对染色脚本，配置测试 10/10。
  - 三方共同 XYZ 6,221,028 点：D LIO、D 代理 VIO、native r2 VIO 仅替换图像位姿。D VIO 减轻文字重影，native VIO 更集中；RGB 与预览、UV 指标均已保存。raw/rectified 差异小；native LIO-only 未显示优势；带 VIO 反馈的 native LIO 不能当纯 LIO。
  - pose6 回灌轮 INCOMPLETE，accepted 因子实际修正仅约 3e-6 rad/13 µm 均值，且 VIO gap 3.6 s。plane-map ON 短窗确认生效但 VIO 180→131、max gap 0.8 s，跨 run UV 比较不能作为收益证据。
  - 当前二进制在线 B+代理 VIO 仅取色全段发生米级发散：669.49 m 路径、8.554 m 最大单步、终点 `[251.86,-599.48,-75.24]`；PCD 568 万点结构有效但已标 `INVALID_FOR_ACCURACY.txt`，不得用于对比或精度结论。
- **Next Gate**: 在线接入前先隔离 VIO/B 图像处理与帧消费时序，并为 runner 增加路径长度、最大单步/终点异常的分叉门；plane-map 需同轨迹或同次状态证据，不能用跨 run UV 差替代。保留离线共同观测 PCD 作为诊断，不称完整地图或 ATE。

## Task 15: 输出清理、运动门、DDS 容量与 r5 同次 VIO 取色核验
- **Status**: `completed_with_negative_color_result`
- **Priority**: high
- **Completion Evidence（2026-12-13 晚）**:
  - 清理 2026-12-12 前可再生成大产物 **697 文件 / 83.47 GiB**，失败 0；保留清单、TUM/CSV/JSON/预览与近期结果。runner 新增单步、20 s 窗口平均路径速度、可选路径/终点距离运动门；异常历史失败轮已回填 `INCOMPLETE`，配置测试随后增至 17/17。
  - r3/r4 因 CycloneDDS participant-index 初始化失败，0 帧/0 TUM/0 PCD，已标 INVALID。新增显式 `--cyclonedds-max-auto-participants`（默认 0 不变，10–120 可选）及 3 项测试；r5 使用 64 后正常，未改 SLAM 参数。另增 VIO 自动补录策略测试，最终配置测试 **19/19** 通过。
  - r5 `online/bright_b_vio_color_full_r5_diag` 为完整 VALID 轮：pre/post/VIO 658/658/636 行，max gap 0.20/0.20/0.40 s，path 22.342/22.343/22.718 m，运动门 pass；412 accepted。完整在线彩色 PCD **8,602,838 点**，XYZ 有限、非黑 RGB 100%，无体素降采样/空间去重。
  - 同次 250 个隔帧 body 扫描与 pre/VIO TUM 完成固定 XYZ 配对：**3,435,163 共同点**，UV 差 P50/P90=2.10/5.70 px，RGB MAE=3.68；固定视角梯度 mean/P90 从 LIO 39.94/71.72 小幅变为 VIO 38.96/68.62。VIO−pre 平均 8.40 mm/0.141°，确认位姿更新和取色链路生效，但文字重影未解决。
  - 跨 run native r2 轨迹在约 27 s 后与 r5 相差约 1.5 m，直接替换产生数百像素 UV 差；该三方 PCD 不用于 native 画质/精度排名。失败 r1 的 VIO 供给日志为 380 processed/74 no_pose/71 gap，r2 564/26/22，r5 600/14/10；相关性不是根因证明。
- **Next Gate**: 若继续排查失败 r1，应记录逐帧图像匹配状态、实际相机位姿样本/时间和处理耗时，定位 `gap/no_pose` 放大机制。当前不得宣称 VIO 取色改善、超过 native、ATE 提升或失败分叉已修复；任何精度结论仍需同次完整序列、重复回放和真值/同口径参考。详细数据与边界见 `debug-bright-pcd-drift.md` 2026-12-13 晚章节。


## Task 16: 轻量 VIO 输入、扫描几何与视觉回灌增益诊断
- **Status**: `in_progress`
- **Priority**: high
- **Completion Evidence（2026-12-14）**:
  - 定位并修复轻量 topic 两层接线问题：LIO 显式参数表遗漏 `vio_frame_topic`；Humble 多参数文件合并时 `extra_overrides` 的原始 frame topic 覆盖动态 launch 值。VIO 现在优先读取独立 `vio_frame_topic`，原始大帧继续供 B。
  - 40 s 有效轻量轮 r3：received/missing=368/5，exact=356、reused=0、VIO TUM 356、B accepted 167；对照 r1/r2 实际仍订阅大帧，分别为 332/32、238/53。均为短窗，不作精度结论。`queued` 已核实是位姿历史长度而非待处理图像队列。
  - 严格扫描几何和 `vio_preserve_scan_geometry` 开关已编译，`test_vio_match` 与 `test_split_types` 通过；r3 未发生复用，故在线几何效果仍未验证。
  - r4 导出完整 H/b/P、LS/Kalman 步长和图像网格。115 帧全部满秩；无先验 LS P50=0.00599 rad/2.90 cm，Kalman P50=7.62 µrad/0.0443 mm，理论解与实际提交一致，cap/limit 未触发。
  - 修正离线脚本的 P 平方根错误后，`P^(1/2)HP^(1/2)` 最小/中位/最大方向特征值 P50=1.26e-5/9.45e-4/0.0334，支持先验主导且各向异性明显。大 LS 位移主要在弱位置方向，不应直接视为可实现的恢复量。
- **Next Gate**: 不直接放大 P/H。先做固定图像/地图/初始位姿的非线性扰动恢复与协方差一致性核验；在无其他重负载任务时完成完整序列和全量彩色 PCD，再决定是否调整观测模型、历史状态或延迟更新。详细证据与限制见 `debug-bright-pcd-drift.md` 2026-12-14 节。


### Task 16 追加：r6 完整输出与延迟更新证据（2026-12-14）

- r6 `bright_b_vio_color_full_r6_light_strict` 为完整 VALID 回放，输出并全量核验 **7,500,154** 点无降采样彩色 PCD；pre/post/VIO 614/614/561，accepted 187，严格几何在 3 次复用中实际执行，但无逐图 trace/旧行为 A/B。
- 延迟统计：r6/r5 host−factor 中位约 **100 ms**、P90 约 **200/101 ms**；图像与 host 位姿间隔 r6 最大 **27.7 cm/4.64°**、r5 最大 **14.8 cm/3.65°**。当前是 `T_image_from_host` 映射到当前 host，不是历史状态更新后重传播。
- r6 与 r5 轨迹/覆盖差异大，禁止直接做收益归因或精度排名。下一轮优先 IMU 传播分段记录、非线性扰动恢复和延迟状态语义；不要继续搜索 Huber/颜色参数。

### Task 16 追加：方案 B 进入功能冻结（2026-12-14）

- 后续收尾按已批准规格 `.trae/specs/b-freeze-20261214/spec.md` 执行，最终报告为同目录 `freeze_technical_report.md`。B 不再扩展为高精度建模主线，不新增直接光度 BA、全局优化、纹理融合或历史状态重写。
- r12 完整 Bright 回放为 `VALID/CLEAN_EXIT`，全量彩色 PCD **8,680,630 点**，SHA-256 `49de025815a3678c21a08e6f72b594b8374a03037f4a240fa3386b8120fa734e`；这是完整性/覆盖证据，不是 ATE 或精度提升证据。
- B-04 非线性扰动、B-05 固定观测几何 A/B 与自然复用 trace 已完成；B-03-B/C blocked；r6 5873 s 根因、内部 IMU/点面/地图版本链及 state-stage 开启时退出 SIGABRT/SIGSEGV 仍未解决。后续只允许复现缺陷修复、构建维护、独立模块提取和对照实验。
