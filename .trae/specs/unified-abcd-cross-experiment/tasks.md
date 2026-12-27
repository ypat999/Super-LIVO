# A/B/C/D 统一交叉实验架构 - 实施计划

## Task 1: 固定工作树边界并升级版本化消息/构建矩阵
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 记录 A/B/C/D、FL2、Super-LIO 当前 HEAD、未提交文件和本任务允许触碰的文件；不回滚其他 agent 修改。
  - 在 `fast_livo_split_msgs` 增加显式 pose/image/host 时间、更新等级、深度来源和轨迹来源所需字段，保留旧字段及兼容默认值。
  - 明确 schema 版本迁移、QoS、独立/组合构建选项；保留 `a_pipeline` 与旧 A odom exporter。
- **Acceptance Criteria Addressed**: AC-1, AC-4, AC-5
- **Test Requirements**:
  - `rule` TR-1.1: 消息生成、C++/Python 导入和旧字段默认值测试通过；旧 schema 被明确拒绝或迁移，不发生静默误读。
  - `rule` TR-1.2: A/B/C 各自目标与 D 四个包按依赖顺序至少完成配置/编译检查；缺少 Super-LIO/FL2 时只禁用对应目标。
  - `rule` TR-1.3: 形成本次修改文件白名单和 source hash 清单，未出现 A/B/C 主算法文件的整文件回退或格式化。
- **Notes**: D `ws_src` 未跟踪，历史基线不可由 Git 单独证明；只记录当前快照与本轮实际改动。证据：`/tmp/unified_abcd_git_baseline.txt`、`/tmp/unified_abcd_source_baseline.sha256`；独立 overlay `/tmp/unified_abcd_ws` 构建并通过 D 单元测试。A/C combo 目标分别在 `/tmp/unified_a_build`、`/tmp/unified_c_build` 编译通过。

## Task 2: 统一 pose_time、图像切刻与坐标/外参契约
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - FL2 明确填充 `pose_time=last_lio_update_time`、`image_cut_time`、`scan_end_time`、header 和 state odom stamp；区分图像切刻与扫描尾。
  - Super-LIO 用实际 `NavState` 和 ESKF/测量时间填同一契约，并通过只读 getter/配置证据确定 T_wi/T_wl/T_il；处理 `odom_robo`。
  - ROS 适配器声明 `pose_time_source`，不再让消费者依赖隐式 `frameStamp()` 猜测。
  - 统一外参加载、有限性/正交性检查和 manifest dump；为 A/B/C 提供同一 host history 查询。
- **Acceptance Criteria Addressed**: AC-1, AC-6
- **Test Requirements**:
  - `rule` TR-2.1: 至少三组非单位 T_il/T_lc/T_robo 的 `T_wl=T_wi*T_il`、`T_ic=T_il*T_lc`、body↔world 转换和消息往返通过。
  - `rule` TR-2.2: FL2 合成 MeasureGroup 或真实短 bag 样本中可同时读到不同的 pose/image/scan 时间；Super-LIO 输出帧的 pose_time 与实际状态来源一致。
  - `rule` TR-2.3: 错误 body、非有限外参/位姿和不一致配置被拒绝并给出原因；不通过只改标签掩盖 NavState 语义。
- **Notes**: Super-LIO NavState/ESKF=`T_wi` 已由源码确认，默认改为 `imu`；B/A 的 lidar 因子由公共桥按实际 T_il 转换，C 保留 imu/T_ic。三组非单位外参测试、v2 回退/v3 显式时间测试通过。Super 实 bag 帧 stamp 与 `NavState.timestamp` 一致；FL2 本轮短冒烟未出首帧，因此其 pose/image/scan 三者差异尚缺运行样本，不能标记完全验收。

## Task 3: 统一因子邮箱、帧配对、幂等与全链路 trace
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 在 D 公共层实现 latest-only 与有界按 LIO frame/image id 配对策略；统一 `(source, sequence)` 幂等、未来等待、过期/非法终态消费和重复统计。
  - 因子携带 image raw/capture、pose/host time、create wall time、update level、depth source；保留逐观测 host_stamp。
  - 统一 trace 字段和结果枚举 `future_wait|stale|duplicate|filtered|rejected|frame_mismatch|bad_schema|no_match|applied`，记录观测/残差行和更新量。
- **Acceptance Criteria Addressed**: AC-2, AC-6
- **Test Requirements**:
  - `rule` TR-3.1: 合成测试覆盖新鲜/未来/过期/乱序/重复/不同 source/sequence、暂不匹配和队列溢出；未来可重试，终态不重复更新，旧因子不钳制到新帧。
  - `rule` TR-3.2: Super-LIO 每帧两次 `ExternalObserve()` 不产生重复更新；FL2 同一 sequence 在 stale/reject/apply 路径均只终态消费一次。
  - `rule` TR-3.3: trace 与 stats 对账一致，缺失值为 null，`published/received/consumed/applied/rejected/stale/future/duplicate` 可区分。
- **Notes**: `(source,sequence)` 有界去重、未来重试、终态消费和双 ExternalObserve 去重已实现。真实 SB（旧轨迹语义版本）：published=292、applied=30、stale=187、duplicate=238；SA：published=13、applied=9、stale=3。stale 仍高，未通过放大 max_age 掩盖；B 导出 trace 记录 snapshot stamp、匹配 lio sequence 与 host_pose_time。尚缺覆盖队列溢出/乱序的宿主级合成状态机测试，故保持 in_progress。

## Task 4: 统一 raw/post 轨迹、参数快照和实验运行证据
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 为 FL2 LIO raw、FL2 修正后、FL2 VIO post、Super-LIO raw/post 和各视觉 arm 定义独立 topic；移除同名 `/aft_mapped_to_init` 混源。
  - record/summarize 记录 body、pose_time、update_level、source 和实际覆盖区间；无真值时不输出精度结论。
  - 运行器原子新建 OUT，保存实际参数、QoS、bag hash、source hash、domain/CPU、PID/退出码/信号和 `node_status.tsv`。
- **Acceptance Criteria Addressed**: AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-4.1: 两个发布者同时运行时话题列表和 TUM 来源可区分；raw 与 pose6 corrected 的时间/sequence 可关联，不再出现混源轨迹。
  - `rule` TR-4.2: 已存在的 OUT 被拒绝且 sentinel 文件不变；一次 dry-run/短运行生成完整 manifest、实际参数和节点退出状态。
  - `rule` TR-4.3: summarize 对缺失计数输出 null，对无真值输出 `no_groundtruth_poses`，不把 TUM 行数当有效评估时长。
- **Notes**: S0/SB/SC 均生成独立 `pre_visual.tum`/`post_visual.tum`、`node_status.tsv` 和多轨迹 summary；S0 各约 710 行，时间区间可关联且无真值返回 `no_groundtruth_poses`。已有 OUT 拒绝测试 rc=2、sentinel 不变；实际参数/配置、domain、bag、source hash 记录在 manifest。

## Task 5: 实现宿主 LIO 米制深度服务并接入 C
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2, Task 3
- **Description**:
  - 复用 FL2 `_pv_list/feats_undistort` 与 Super-LIO body/world cloud，定义带 stamp、frame、T_il、逐点时间可选的深度输入。
  - 实现可测试的投影/z-buffer 或最近邻深度生成：输入当前相机位姿、host 观测和扫描/地图点，输出米制 depth、valid、source、stamp、variance。
  - C exporter 接入该深度源；保留 C 射线/像素/id/host_stamp 和质量语义。深度 miss、尺度无效或历史缺口显式拒绝，不回退未验证 VIO rho。
- **Acceptance Criteria Addressed**: AC-3, AC-6
- **Test Requirements**:
  - `rule` TR-5.1: 合成平面/遮挡/越界/无点/非单位外参测试证明深度投影、有效性和坐标转换正确；深度点与观测 id/host_stamp 不丢失。
  - `rule` TR-5.2: C `scale_valid=false` 不再无条件阻断有效 LIO 深度；LIO 深度无效时返回 `metric_depth_unavailable` 或具体历史原因，且 `published` 不增加。
  - `rule` TR-5.3: 真实或录制 LioFrame 上输出 depth hit/miss、source/stamp 和投影误差统计；若仍无真实 C 因子，保留逐帧 future/history/depth 证据。
- **Notes**: `test_depth_service` 严格编译/ASAN/UBSAN 与 CTest 通过；`fromHostRays` 默认禁止 rho 回退，C 不再要求独立 VIO `scale_valid`。最终 SC（`/tmp/unified_abcd_superfinalc_004648/SC`）记录 depth_hit=2、depth_miss=184、future=19、rejected=6、published=0；`export_trace.csv` 已落盘，明确显示 `metric_depth_unavailable`/`future_snapshot`。未伪造 applied，C 仍需改善深度覆盖或标定/时间配对后才能闭环。

## Task 6: 统一 Super-LIO 宿主更新与轨迹语义
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2, Task 3, Task 4
- **Description**:
  - 将 bridge 的实际状态口径、T_il/T_ic、odom_robo 和 18D 索引接入统一配置；保留现有 `UpdateObserve/UpdateObserveFull` 符号与每帧双调用去重。
  - 区分 post-update-pose6、iterative-reproj-6 和 observation-only；按来源选择正确的世界左乘/身体右乘与重投影外参。
  - 发布独立 raw/post 状态和 trace；保留 Super-LIO 主 app 既有行为，默认注入关闭。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-4, AC-5
- **Test Requirements**:
  - `rule` TR-6.1: 非单位 T_il/odom_robo 下 pose/reprojection 更新方向、外参和 18D 索引测试通过，非 pose 状态不被越界写入。
  - `rule` TR-6.2: 合成 NaN/过期/错误 body/重复/未来因子测试通过，关闭注入不改变状态。
  - `rule` TR-6.3: 至少一组真实 bag 中 A/B/C 任一可用因子完成 received→applied/rejected 对账，raw/post odom 独立可录；无因子的 arm 记录明确阻塞。
- **Notes（验收证据）**: 最终 SB `/tmp/unified_abcd_superfinalb_004444/SB`：published=268、applied=31、rejected=1、stale=165、duplicate=245；`factor_trace.csv` 与 export trace 可按 sequence 对账，pre/post TUM 均正常，无真值时为 `no_groundtruth_poses`。S0 `/tmp/unified_abcd_superraw_004124/S0` 验证 inject=false 时 pre/post 仍独立发布、calls=1536/disabled=1536。Super 单元测试全通过。

## Task 7: 统一 FL2 宿主更新、状态所有权和崩溃边界
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2, Task 3, Task 4
- **Description**:
  - 将现有 FL2 B pose-6 路径泛化为 A/B/C 通用因子宿主；统一使用当前图像切刻状态、外参转换、19D 协方差和曝光槽保护。
  - 保留 `post-update-pose6` 等级；明确 `state_propagat`、IMU 前向链、下一帧锚点和地图未重写的限制，发布 raw/corrected 独立轨迹。
  - FL2 VIO 标注 `native-photo19d`（同进程原生）或 `proxy-photo19d`（独立代理、cloud-proxy）；零/无效光度更新不发布非零位姿因子。
  - 对首帧 StateEstimation 崩溃与退出段错误分别记录/定位；若统一重建仍复现首帧崩溃，做最小 ASAN/尺寸检查，不修改 A/B/C 主算法。
- **Acceptance Criteria Addressed**: AC-2, AC-4, AC-5
- **Test Requirements**:
  - `rule` TR-7.1: 19D pose6 合成更新保持曝光槽和非位姿状态索引正确，协方差对称/有限且位置信息合理下降；非法先验被拒绝。
  - `rule` TR-7.2: FL2 真实短 bag 至少完成 LIO 独立出帧和一种视觉因子消费或明确 no_match/stale 证据；VIO 不再与 LIO 共用轨迹 topic。
  - `rule` TR-7.3: 节点退出码/信号被记录；若存在崩溃，明确是首帧数值阶段还是 SIGINT 退出阶段，不能以 runner rc=0 掩盖。
- **Notes**: 不宣称 pose6 修正等价完整 19D 光度紧耦合，也不证明地图/IMU 全状态已闭环一致。首次 FL2 冒烟 `/tmp/unified_abcd_fl2_001851` 未出首帧，原因是中继漏传 `img_time_offset`；修正后 `/tmp/unified_abcd_fl2_005255` 正常出帧，B 的 seq=1/2 均 `applied`（16/20 rows，dr/dp≈1e-7），export/factor trace 可对账。TR-7.2 的 B 路径已通过；FC/FA/VIO 未逐项验收。Review 修复后的最终 `/tmp/unified_abcd_fl2_014149` 出帧至 769，B 两次 applied、一次 stale，未见段错误/进程死亡，launch_wait_rc=0；槽位冻结与 IMU 重锚已生效。C 专用 `fl2_c_lio_node` 已完成编译和 schema 范围修复，未在本轮重复其首帧实验。

## Task 8: 收敛 A/B/C exporter 到统一输入/输出契约
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2, Task 3, Task 5, Task 6, Task 7
- **Description**:
  - A: 保留独立 raw frame 供给与 6D/m 维共序号；统一 pose_time/image_time、correction stamp 和 update level，保留旧 odom-delta 入口。
  - B: 统一原始 header 只加一次 offset、snapshot/obs 时间、T_wb/T_bc、世界点和 sequence；增加按帧配对/时延统计，不放宽安全门。
  - C: 复用统一 host history、外参和深度服务；保留独立 C VIO 仅作诊断，不把其世界坐标混入宿主因子。
  - 三者输出统一质量、depth source、observation host_stamp 和拒绝原因；不改主 pipeline 数值算法。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-3, AC-4
- **Test Requirements**:
  - `rule` TR-8.1: A/B/C 快照转换测试均通过，证明像素、point id、host stamp、外参、质量和 sequence 不丢失。
  - `rule` TR-8.2: A 的 raw-frame 接线无循环等待；B 不重复加 offset；C 不再因未验证 rho 静默生成宿主世界点。
  - `rule` TR-8.3: 三个 exporter 分别在真实/录制输入上输出 published/rejected/no_history/future/depth_miss 计数；不能只报告 published。

## Task 9: 统一组合 launch、交叉矩阵与对比报告
- **Status**: `in_progress`
- **Priority**: medium
- **Depends On**: Task 4, Task 6, Task 7, Task 8
- **Description**:
  - compose 支持 `host=fl2|superlio`、`visual=none|a|a_pipeline|b|c|fl2_vio`、深度源、邮箱模式、注入等级和独立轨迹；启动前校验非法组合。
  - ABC runner 扩展为可复现 S/F × 0/A/B/C/VIO 矩阵，支持单组重跑、独立 domain/CPU、降速和原子输出；不覆盖其他 agent 正在使用的目录。
  - 汇总表按 `observation-only/post-update-pose6/iterative-reproj-6/proxy-photo19d/native-photo19d` 分组，列出窗口、帧数、深度、拒绝、时延和轨迹来源。
- **Acceptance Criteria Addressed**: AC-4, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-9.1: 所有 launch Python/shell 语法与参数解析通过；非法 host/visual/inject/depth 组合在启动前报错。
  - `rule` TR-9.2: 至少完成 S0、SA 或 SB、F0、FB/FC 或 FL2-VIO 的短窗冒烟，并有逐组 manifest、trace、TUM/退出状态；未跑组合明确标 blocked/not-run。
  - `rubric` TR-9.3: 实验可解释性；scale 1–5；1=只有成功计数，3=字段基本齐全但对账困难，5=manifest→逐帧 trace→TUM 可对账且等级/深度/窗口/限制清楚；阈值 >=4。
- **Notes**: 不做严格同起止时间 ATE 排名；无真值不宣称精度改善。Retail_Street 全矩阵已执行：Super S0/SA/SB/SC、FL2 F0/FV/FA/FB/FC，以及 Super+FL2 proxy VIO。最终 SA-diag 236/217、SB 396/142、SC-start 11/2、FA-diag 227/177、FB 445/91、FC 27/1（依次为 published/applied）。FV 与 SV 均输出独立 `vio_post.tum`；SV processed=497、VIO TUM 533 帧。证据目录和限制见 `solution_d_fastlivo2/README.md` 的 “Retail_Street 全矩阵（2026-12-07）”。A 的默认曝光位姿路径与无退化签名只跟踪行为仍是后续算法实验项；SC 需从起点初始化，C 的 future/depth miss 较多。launch 生成、非法组合拒绝、shell/python 语法、已有 OUT 原子拒绝和 summary trace/node_status 检查通过。runner 已支持 `EXTRA_SETUP` 与 `START_OFFSET`，避免覆盖其他 agent 的 D install。修复了空 `extra_params_file` 回退到 `split_example.yaml` 导致 `frame_topic` 被覆盖的问题，新增 `empty_params.yaml` 并让 VIO 加载最终覆盖。

## Task 9A: FL2 LIO + C 图像修正的彩色 PCD 补充验证

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 7, Task 8, Task 9
- **Description**:
  - 复用统一 `visual:=c inject:=true` 通路，禁止把 superlio+FL2 proxy VIO 或原生 FL2 光度更新混入本组。
  - 新增仅着色消费者，使用 C 因子修正后的 `/lio/fl2/post_visual_odom` 和同一 LioFrame 的 `point_b` 输出 binary RGB PCD。
  - 输出 F0 无注入基线与 FC 组的 PCD、pre/post TUM、C export/host trace、节点日志和退出状态；验证外参方向与 PCD 字段。
- **Acceptance Criteria Addressed**: AC-4, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-9A.1: `T_ci=T_cl*T_il^-1` 非单位外参合成测试通过；split/RGB CTest 3/3、Python 14/14、visual adapters 1/1。
  - `rule` TR-9A.2: F0/FC 均写出 `x y z rgb` binary PCD，xyz 全有限且 RGB 非黑；FC 至少一个真实 applied，并按相同时间戳对账 pre/post。
  - `rubric` TR-9A.3: 明确区分“链路打通/PCD 已输出”和“C 改善颜色精度”；scale 1–5，1=只有点数或主观图，3=有 trace/PCD 但无 pre/post 对账，5=有真实 applied、逐帧位姿差、覆盖/退出限制且不夸大；threshold >=4。
- **Completion Evidence**:
  - 新增 `fl2_lio_rgb_node.cpp`、`rgb_pcd_path/rgb_undistort` 等 launch 参数和 `cameraFromImuExtrinsic()`；独立 overlay `/home/ywj/slam_data/output/fl2_lio_c_rgb_20261207/install` 构建成功。该节点不调用 VIO `processFrame()`，不发布 VIO pose factor；`rgb_pcd_path` 与 `enable_fl2_vio:=true` 组合启动前拒绝。默认按 OpenCV K/D 去畸变，`rgb_undistort:=false` 保留 raw 口径。
  - **最终 undistorted 结果**：F0_base3 为 1,544,000 点，FC_c3 为 927,262 点，均 xyz 全有限、RGB 100% 非黑。FC_c3 seq=33/37 applied（40/332 行），dp=0.000960/0.004002 m，最大 dr=3.10333e-4 rad；pre/post 同时间戳对账与 trace 一致。F0_base3 无平移修正。raw 历史 FC_c2 另有 seq=20 applied（0.799 mm），不与最终 undistorted 点数混用。
  - 首轮 FC_c1 使用错误的 split 默认 `T_il`，published=1 但 host rejected/applied=0；在 override 显式写入 Retail `T_il=[0.04165,0.02326,-0.0284]` 后，后续组 `T_il_mismatch=0` 且出现 applied。没有放宽深度、残差、信息或时间门限。
  - FC_c3 另有 3 个 rejected；C export published=5、future_snapshot=62、depth hit/miss=245/61。严格 scan-image cut 匹配仅使用部分图像，运行时延导致 F0/FC 点数与窗口覆盖不同，不能据此做颜色精度或覆盖率排名。
  - 两组 RGB 节点均干净退出，PCD 已保存；FL2 LIO 节点 SIGINT 后 `exit -11`，作为既有退出问题单独记录，不记为 RGB 失败或整组零崩溃。
  - **TR-9A.3 自评 4/5**：有真实 applied、pre/post 数值对账、trace、PCD hash 和限制；扣分是最终组 applied 仅 2 个、最大修正约 4 mm、未完成同点集多视角颜色配对和独立真值，故不宣称 C 提升着色精度。
  - 证据目录：`/home/ywj/slam_data/output/fl2_lio_c_rgb_20261207/`；最终 hash/空白检查：`evidence/final_sources_and_pcd.txt`。

## Task 10: 全量回归、差异审查和独立验收
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 9
- **Description**:
  - 以独立 overlay 重建受影响目标，运行 D/A/B/C 现有及新增测试；记录命令、日志、退出码和未运行项。
  - 逐文件审查 A/B/C/D、FL2、Super-LIO 差异，隔离其他 agent 修改；不暂存、不提交、不回滚。
  - 队列清空后进行一次全新上下文的只读独立 Review，修复所有 actionable findings。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-3, AC-4, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-10.1: 所有要求的构建/测试命令和退出码有日志；失败或未运行项明确列出，不能用历史通过替代最终版本验证。
  - `rule` TR-10.2: 修改文件清单与任务白名单一致，无子模块指针意外变更、无构建产物入库、无其他实验文件删除。
  - `rubric` TR-10.3: 交付可复现性与边界表达；scale 1–5；1=无法选择正确组合，3=能启动但限制不清，5=命令、矩阵、支持等级、深度/时间/轨迹语义和未验证项完整；阈值 >=4。
- **Notes（本轮证据）**: 独立 overlay 构建 D 四包成功；`test_split_types`、`test_depth_service`、`test_visual_adapters`、`test_esKF_pose_adapter`、`test_eskf_update_direction` 全通过；A 3/3、C 2/2 测试通过；Python v3 消息导入/默认值通过。hash 对账显示基线后有 27 个源文件变化，均位于允许的 combo/export/message/adapter 边界；未改 A/B/C 主 pipeline 数值算法，未提交、未回滚其他 agent 工作。独立 Review 的 P1 已修复：C 实际生效 K 不再重复乘 scale（D 与 C 专用 exporter 同步修复）；FL2 pose6 通过 `fl2PoseOnlyDelta` 冻结槽 6..18，并同步 IMU 前向链。P2 统计/序号改为 atomic。新增槽位冻结断言通过。Retail 最终版本独立重建 D 四包成功；`fast_livo_split` 2/2、`visual_factor_adapters` 1/1、`super_livo_split_bridge` 2/2 CTest 通过，Python launch/summary 与 runner shell 语法通过。最终 source hash 对账 `changed_count=28`，仍限于允许的 combo/export/message/adapter 边界；新增配置/launch/README 不属于原始 56 文件 hash 清单。未提交、未回滚其他 agent 工作。
