# FL2 LIO × C 与 FL2 VIO 差距归因及参数验证 - 实施计划

## Task 1: 冻结当前版本并准备独立 Retail 实验入口

- **Status**: `pending`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 记录 D/C/FL2 当前 source hash、已有构建时间和进程状态；不覆盖并发构建。
  - 建立 `/home/ywj/slam_data/output/fl2_c_vs_vio_20261208/` 与独立 overlay；
    若现有最新 overlay 已包含全部修复且可验证，则只记录其 hash，不重复编译。
  - 复用/扩展回放脚本，支持 F0/FC/FV、额外 C overlay、factor debug、pre/post/
    VIO TUM、彩色 PCD 和实际窗口汇总；每组原子新建目录。
- **Acceptance Criteria Addressed**: AC-1, AC-4
- **Test Requirements**:
  - `rule` TR-1.1: shell 语法、launch Python 编译和参数解析通过；非法组合仍被拒绝。
  - `rule` TR-1.2: manifest 包含 source hash、实际 override、domain、窗口和输出路径；
    已有目录拒绝覆盖，脚本不包含全局 pkill。
- **Completion Evidence**:
  - 独立 overlay 构建成功，`FAST_LIVO_HAS_IMAGE_STATE_HOOK:INTERNAL=1`；
    `factor_debug.csv` 含 `image_pose_*`、`H_host/b_host` 等字段。
  - runner 已修复 ROS double 参数必须为浮点字面量、空 PCD 参数、播放器进程组和
    `SECONDS` 特殊变量问题；输出目录已存在时拒绝写入。
  - 2026-12-08 发现 launch 源文件被并发修改后，后续运行改用 `frozen/` 下的
    launch/C 参数快照；manifest 同时记录当前源码、实际二进制、FL2 静态库 hash。
  - 限制：旧 run 的 manifest 不一定含上述全部字段，按缺失处理而非补造。

## Task 2: 运行 F0、C image、C host 与 FL2 VIO 基线

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 从 bag 起点、90 s 播放窗口、1× 速率运行 F0、C image、C host 和 FL2 proxy VIO。
  - C 使用 Retail 正确 `T_il`、K/D、scale=0.5、lio_scan 深度和默认安全门限。
  - 保存 export/host/debug trace、轨迹、节点状态和彩色 PCD；按 TUM 实际首末时间
    计算覆盖，不把 timeout 当处理完成。
  - 若某组轨迹发散或无有效因子，保留日志并停止该组后续调参，不掩盖失败。
- **Acceptance Criteria Addressed**: AC-1, AC-2
- **Test Requirements**:
  - `rule` TR-2.1: F0/C/FV 均有非空轨迹与实际窗口；C 至少一条 published 因子
    可由 export 和 host trace/debug 对齐，否则记录具体阻塞。
  - `rule` TR-2.2: 彩色 PCD 通过字段、有限 xyz 和非黑 RGB 校验；FL2 LIO 退出
    SIGSEGV 单独记录，不冒充 RGB 保存失败。
- **Completion Evidence**:
  - `F0_base2`：498 行、约 102.8 s，PCD 1,646,356 点且 `PCD_OK`。
  - `FC_image_base`：355 行、约 99.8 s；35 个快照中 32 future、2 published，
    host 1 accepted、1 rejected，完整链路可追溯；PCD 1,267,691 点且 `PCD_OK`。
  - `FC_host_base`：334 行、约 102.8 s；55 个快照均未形成可用深度因子，
    host trace 为空，因此 host 模式只作为负结果，不写 applied=0 的精确率结论。
  - `FC_age05`：35 published、9 accepted、22 rejected，PCD 1,847,454 点且 `PCD_OK`。
  - 后续无 RGB 参数组按 FR-6 不生成 PCD，`pcd_ok=false` 不表示地图校验失败。
  - proxy VIO 首次有效处理见 `FV_vio_cyc3`/`FV_vio_cyc4`；`FV_vio_cyc2`
    零 processed 为资源/启动阻塞。最终 VIO 数字以单独运行的 cyc4 汇总为准。
  - 限制：无真值，未做 ATE；F0/C/VIO 轨迹处于同一 LIO 世界系，但 C 自己的
    `odom.tum` 是独立 VIO 世界，未与 LIO 轨迹混合。

## Task 3: 建立分层差距表并执行预定义单变量矩阵

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 对齐 C snapshot→export→host→image lookup→reprojection→update→post pose；
    统计 future/stale/lookup/depth/outlier/info/dx/applied 的数量与分布。
  - 对比 FL2 VIO 的 processed/no_pose/no_points/total_points/dp/dr、外部协方差和
    状态更新方式，区分适配损耗与模型能力差距。
  - 用户选择扩大扫描。预定义单变量：`max_factor_age_s=0.5`、
    `c.depth_pixel_radius=8`、`factor_info_scale=3`、
    `visual_img_time_offset=0.05/0.15`、`max_pose_gap_s=0.5`、
    `frontend.max_active_points=1800`、`kf.min_flow_px=8`。每组只改一个主要变量；
    可根据基线计数跳过明显无关项或追加同方向一个档位，但不做无界组合。
- **Acceptance Criteria Addressed**: AC-2, AC-4
- **Test Requirements**:
  - `rule` TR-3.1: 生成机器可读 `baseline_comparison.json`，每个主要损耗层有
    计数或明确 null；至少一条因子的时间/残差/权重/dx 可追溯。
  - `rubric` TR-3.2: 归因具体性；scale 1–5；1=只列 applied，3=有分层计数但未区分
    适配与模型，5=时间/深度/残差/信息/轨迹及 FL2 模型差异均可对账；threshold >=4。
- **Completion Evidence**:
  - `baseline_comparison.json`、`factor_funnel.json`、`report_data.csv` 可由
    `aggregate.py`、`factor_funnel.py`、`make_report_data.py` 重算。
  - `FC_cyc_base2` 有完整 export/host/debug 对账：future 23、no depth 21、
    published 24；host accepted 9、rejected 10、stale 1。
  - 成功/拒绝因子的 used/outlier/residual/weight/dx 已按结果分组；C 自身
    `track_fail/imu_dominant/map_rebuild/pub_jump` 纳入同表。
  - 代码证据确认：C 深度仅在导出时补足已有 landmark；FL2 VIO 消费 LIO 点云并
    执行 `processFrame()`；pose6 更新只提交六维位姿。
  - TR-3.1 自评通过。TR-3.2 自评 4/5：时间、深度、残差、信息、轨迹和模型边界
    均有证据；未达到 5 的原因是工作树二进制与后续源码变化、VIO 并行组限制了
    更细的同条件协方差/全状态因果拆分。

## Task 4: 执行扩展矩阵、代表组后段复核与必要修复

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 顺序运行 selected variants，保持相同 bag 起点、窗口和其余参数；至少完成
    6 个附加组，除非明确 blocked/发散并记录原因。
  - 对比 C base 的 accepted/used/residual/dx/applied、轨迹稳定性、实际窗口和 PCD。
  - 对最佳候选或负结果，用未参与选择的更长窗口后段复核；若出现发散、覆盖大幅
    下降或门限异常，立即停止该方向。
  - 若发现代码 bug，先写最小回归测试，再修复并重建受影响目标；否则不改算法。
- **Acceptance Criteria Addressed**: AC-3, AC-4
- **Test Requirements**:
  - `rule` TR-4.1: 每组只改变一个主要参数，override 与 manifest 可证明；至少一组
    完成并给出与 base 的同口径差值。
  - `rule` TR-4.2: 如有代码修改，相关 CTest/Python 测试和 Release 构建退出码 0；
    无代码修改则明确记录。后段复核报告实际覆盖与失败边界。
- **Completion Evidence**:
  - 健康 Cyclone 单变量组包括 `cyc_info3/c2_off05/c2_off15/c2_cfe1800/c2_kf8/
    c2_depth8/c2_gap5`，加上 `cyc_base2` 与早期 `info3`，满足至少 6 个附加组。
    另有 FastDDS 时代的 age/offset/pose-gap 探索，不混入同条件效果排名。
  - 每组 manifest 记录唯一 tag/domain/实际 override；除指定变量外统一 age=0.5、
    rate=0.5、无 RGB、Cyclone。失败的 domain/类型错误/IMU 回退组保留但标无效。
  - `FC_cyc_long` 实际覆盖 LIO 118.6 s、C 108.8 s；仅 1 accepted，后段未恢复，
    停止继续扫描。
  - 本轮未修改 A/B/C 主算法，也未修改 D 算法源码；只修改实验脚本、汇总工具、
    冻结配置副本和 README。`fast_livo_split` CTest 3/3 通过；
    `visual_factor_adapters` 全量测试在 B 用例
    `B factor conversion lost point ids/validity` 处失败；该断言同时检查
    observations 数量、`point_id==201`、body frame 和 valid，仅凭测试日志不能
    确定具体失败字段。C 前段检查在该 B 用例之前通过。该 B 测试/源文件属于
    并发修改范围，未由本任务改写，故不宣称全套通过。
  - TR-4.1 通过：同口径差值见 `report_data.csv`；TR-4.2 按“无算法代码修改”
    及上述测试边界记录，长复核已完成。

## Task 5: 汇总 C 与 FL2 VIO 差距、改进路线和交付证据

- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 4
- **Description**:
  - 生成结果表与简明报告：哪些是工程适配问题、哪些是深度/前端问题、哪些是
    pose6 vs 完整光度/19D/地图的结构性差距。
  - 给出按预期收益和验证成本排序的改进建议，明确不做无真值 ATE/精度排名。
  - 更新 D README 与本任务 Completion Evidence；复核改动范围、hash、空白和未提交状态。
- **Acceptance Criteria Addressed**: AC-1, AC-4
- **Test Requirements**:
  - `rule` TR-5.1: 报告中每个数字可回溯到 JSON/CSV/日志；未运行项为 null 并有原因。
  - `rubric` TR-5.2: 改进建议可执行性；scale 1–5；1=泛泛建议调参，3=有具体模块
    但缺优先级/验证方法，5=每项有证据、预期影响、回归指标和停止条件；threshold >=4。
- **Completion Evidence**:
  - `README.md` 新增“FL2 LIO × C 与 FL2 VIO 的 Retail 参数扫描（2026-12-08）”，
    包含基线、全部主要单变量、长复核、VIO cyc4、旧 native 参考及限制。
  - 改进顺序：传输/资源隔离；C 的 LIO 深度进入跟踪与新地标初始化；host landmark
    跨 KF 一致性；有界 future 重试；pose-gap 仅作插值兜底。每项均有对应失败计数、
    建议观察的回归指标（有效帧、published→accepted、used/outlier、覆盖、轨迹跳变）
    和停止条件（覆盖下降/发散/仅 applied 增加而几何变差）。
  - TR-5.1 通过：所有引用数字来自 `report_data.csv`、run_summary、
    `vio_update_summary.json` 或旧 `native_vio_vs_lio.json`；未运行项为 null。
  - TR-5.2 自评 4/5：有模块、证据、优先级、指标和停止条件；未给出尚未实施的
    代码 patch 或预期精度增益，避免无真值时虚构收益。
  - 最终 `git diff --check -- README.md spec/tasks` 通过；未提交、未暂存。
    `version_evidence.txt` 记录源码/二进制身份，实际实验脚本位于输出目录而非仓库。
