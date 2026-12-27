# FAST-LIVO2 LIO/VIO 拆分与拼接 - 实施计划

## Task 1: 迁移 D 的本机部署配置并消除硬编码路径
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 将 `solution_d_fastlivo2/config`、`launch`、`patches` 与运行/标定脚本迁入 fork 的原生 `config/`、`launch/`、`scripts/`、`patches/`，使用不覆盖上游语义的文件名，例如 `mid360_hik.yaml`、`camera_hik_pinhole.yaml`、`mapping_mid360_hik.launch.py`。
  - `build_d.sh` 可作为 D 的构建入口保留在 D，或迁移到 fork 后由 D 转发；统一通过脚本位置推导 Super-LIVO 根目录，兼容 `/home/ywj` 与原 `/home/ztl`，保留 `JOBS/REBUILD/IMG_TIME_OFFSET/USE_RVIZ` 行为。
  - 更新 `tools/run_fl2_banner4.sh`、D/README 和其他引用；D 保留对比实验与拆分版入口，不重复保存同一份本机配置。
  - 不移动 `.deps/`、`ws/`、`Log/` 或任何构建/运行产物。
- **Acceptance Criteria Addressed**: AC-1, AC-8
- **Test Requirements**:
  - `rule` TR-1.1: 对全仓库相关脚本执行引用检查，旧 `solution_d_fastlivo2/config|launch|patches` 路径无残留；`bash -n` 检查迁移后的 shell 脚本，Python 编译检查 launch/标定脚本。
  - `rule` TR-1.2: 在当前 WSL 环境执行路径解析和至少一次 `JOBS` 受限的配置/构建步骤，日志证明使用新位置；`git status` 无 `.deps/ws/build/install/log` 产物。
- **Notes**: 迁移用户已明确要求；不提交、不暂存其他实验修改，不删除仍需保留的 D 对比实验说明。

## Task 2: 定义版本化 LIO 帧与视觉因子接口及坐标/时间工具
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 在 D 新增独立拆分/适配包（暂定 `fast_livo_split`，消息是否单独成包由最少依赖原则决定），定义 `LioFrame`、`LioState`、`LioMapCaps`、`VisualFactor`、`VisualObservation`、`FactorResult` 和 `InterfaceStats`。
  - 数据字段覆盖 AC-3；将完整 FL2 状态、点方差和平面地图设为可选能力，而不是要求所有 LIO 伪造。
  - 实现 ROS 消息与进程内快照的双向转换、QoS/版本检查、四元数与外参变换、时间戳规范化和有界最新帧邮箱。
  - 明确 `T_wi/T_wl/T_wc`、图像有效时刻、扫描尾时刻、状态误差约定和 `map_mode=full-voxel|cloud-proxy|none`。
- **Acceptance Criteria Addressed**: AC-3, AC-7
- **Test Requirements**:
  - `rule` TR-2.1: 单元测试至少覆盖三组非单位外参/姿态的 `T_wc=T_wi*T_ic=T_wl*T_lc`、body↔world 点转换、四元数 xyzw 和消息往返。
  - `rule` TR-2.2: 时间测试覆盖相同时间、边界容差、乱序、重复、NaN、超龄和禁止外推；邮箱测试验证有界、覆盖计数和序列号。
- **Notes**: 新增公共接口放在 D，避免 A/B/C 反向依赖 FL2；若新增 `.msg`，同步 package/CMake 依赖。

## Task 3: 导出 FL2 核心库并收口 LIO→VIO 数据边界
- **Status**: `completed`（序列化子集；完整只读体素地图未跨进程传递）
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 在 fork 中做最小必要的构建调整：导出/安装现有 `vio`、`lio`、`pre`、`imu_proc`、`laser_mapping` 库及必要头文件，使 D 能复用而不是复制算法。
  - 将 `handleLIO` 后供 VIO 使用的数据整理为只读快照：`_state/state_propagat`、`feats_undistort`、`_pv_list`、`voxel_map_`、时间戳、外参和图像配对信息；明确所有权与锁边界。
  - 将 VIO 后的状态/输出整理为结果快照，保留原有发布、轨迹和 PCD 行为。
  - 不改变 `sync_packages` 的图像-LIO 调度顺序和原有数值公式。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-6
- **Test Requirements**:
  - `rule` TR-3.1: 原 `fastlivo_mapping` 与 `fast_livo` 包构建成功，导出的目标可被 D 的最小测试程序链接。
  - `rule` TR-3.2: 用合成 `StatesGroup`/点/平面验证快照字段与源对象一致，且无悬空指针；代码审查确认默认路径的 `processImu→handleLIO→handleVIO` 顺序未变。
- **Notes**: fork 中只改本任务必要文件，逐文件记录；不格式化整个 `LIVMapper.cpp`。

## Task 4: 实现 standalone 与 split 拓扑及故障回退
- **Status**: `completed`（序列/时间差、map_mode、独立时间中继、有界队列和故障拒绝/恢复均有测试；cloud-proxy 限制保留）
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 在 D 提供 `fl2_lio_node`、`fl2_vio_node`（或等价的可配置单节点进程）和 launch；支持 `standalone`、`split` 与 `external-lio`。
  - standalone 继续调用原流程；split 通过 Task 2 的 intra/ROS 通道传递 LIO 帧，VIO 节点按图像时刻取匹配快照。
  - 实现有界队列、序列号、时间差/丢帧/覆盖统计、地图能力协商、断流检测和 LIO 独立继续输出。
  - 先实现可序列化的 LIO 状态和点云子集；完整体素平面/点方差通过 intra 只读视图或明确的地图消息扩展，ROS 缺省标记为降级。
- **Acceptance Criteria Addressed**: AC-2, AC-4, AC-7
- **Test Requirements**:
  - `rule` TR-4.1: 启动参数/话题错误时给出明确错误；正常 short-bag 冒烟中 LIO 与 VIO 的收发序列号和时间差可统计，至少各产生有效输出。
  - `rule` TR-4.2: 故障注入覆盖 VIO 停止、LIO 帧超龄、图像无匹配和地图不支持；LIO 输出不中断，进程无崩溃/死锁，恢复后不接受旧帧。
  - `rubric` TR-4.3: 拓扑可诊断性；scale 1–5；1=仅崩溃日志，3=有话题和帧数，5=每帧来源/时间差/丢弃原因/map_mode/接口类型齐全；threshold >= 4；证据为运行 manifest 与统计输出。
- **Notes**: 若完整跨进程体素地图成本过高，本任务不得把 cloud-proxy 标成 full-voxel；保留 FL2 原单体作为完整紧耦合基线。

## Task 5: 建立通用因子到宿主 ESKF 的适配与数值门控
- **Status**: `completed`（数值测试通过；注入闭环未做精度/实 bag 验证）
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 在 D 实现统一因子适配器：6 维位姿因子（H/r 或 H/b）、m 维重投影观测、可选 FL2 19 维专有因子能力标识。
  - 实现 SE3 右/左扰动、世界系平移、IMU/LiDAR/相机外参和协方差坐标系转换；提供噪声、Huber、信息上限、最小观测数、新鲜度和 NaN 门控。
  - 对接 Super-LIO 的 `UpdateObserve`、`UpdateObserveFull` 和 B 的迭代内钩子时分别保留其残差符号与状态列约定；不能把 18 维与 19 维状态直接 memcpy。
  - 默认关闭视觉注入；无有效因子时不调用会改变状态的更新。
- **Acceptance Criteria Addressed**: AC-5, AC-8
- **Test Requirements**:
  - `rule` TR-5.1: 至少三组合成姿态/深度的重投影残差解析 Jacobi 与中心差分满足绝对误差 `1e-6` 或相对误差 `1e-3`；6 维位姿因子覆盖零残差、左右扰动和外参杆臂。
  - `rule` TR-5.2: NaN、后方点、超龄、观测不足、协方差非法和超限信息均被拒绝并有计数；关闭/空因子路径不改变测试 ESKF 状态。
- **Notes**: 复用 A/B/C 已有数学实现，避免复制一份会漂移的残差公式；D 只放统一转换与编排。

## Task 6: 接入 Super-LIO 与“Super-LIO + FL2 VIO”
- **Status**: `completed`（数据链路；因子注入仅编译/单测）
- **Priority**: high
- **Depends On**: Task 4, Task 5
- **Description**:
  - 在 D 新增 Super-LIO 适配可执行/库，复用 `ROSWrapper`、`SuperLIO::onLioOutput/onDenseCloud/degeneracySnapshot`，将 T_wl、body/world 点、时间和退化信息发布为统一 LIO 帧。
  - 将其接入 FL2 VIO 的 cloud-proxy 模式；明确 Super-LIO 的协方差/平面能力和 FL2 所需 `pointWithVar.normal/var` 的来源，缺失字段不得伪造为高精度平面。
  - 将 FL2 或其他来源的通用因子接回 Super-LIO ESKF；保持 C++20 与现有 Super-LIO ABI。
  - 提供独立的构建选择，缺少 Super-LIO 时可只构建 FL2 拆分核心。
- **Acceptance Criteria Addressed**: AC-5, AC-6, AC-7
- **Test Requirements**:
  - `rule` TR-6.1: Super-LIO 适配目标编译通过；合成 `OutputData` 转换后位姿、点云、时间和退化字段与源一致。
  - `rule` TR-6.2: 短 bag/模拟帧下至少完成“Super-LIO 输出→统一帧→FL2 VIO 消费”的链路；结果明确记录 `cloud-proxy` 或实际支持的地图模式。
  - `rule` TR-6.3: 关闭注入时 Super-LIO 的输出路径不新增状态更新；无效因子不会导致 NaN 或轨迹中断。
- **Notes**: 不回滚或提交 Super-LIO 当前未提交修改；若必须增加公共 getter，保持默认行为并单独记录子模块差异。

## Task 7: 接入 A/B/C 并保留 C 独立 VIO
- **Status**: `in_progress`（A 在线 odom-delta 导出器合成测试通过；B/C 独立 pipeline 宿主编译/启动通过，真实 bag 因子产出验证中；未改 A/B/C 源码）
- **Priority**: high
- **Depends On**: Task 5, Task 6
- **Description**:
  - A：将统一 LIO 帧转换为 `submitOdom/submitWorldCloud/submitBodyCloud/submitDegeneracy`，并将其修正输出适配为通用 6 维因子；保留现有 `inject/reinject` 互斥与默认关闭语义。
  - B：复用 `VisualFactorSnapshot`/`VisualFactorMailbox` 和 pipeline 输入，将固定世界点、像素、外参、质量与退化信息转换为通用重投影因子；保留迭代内重线性化所需数据。
  - C：复用 `FactorSnapshot`、`FactorMailbox` 和已有 `visual_c_lio_app`，只增加统一接口转换；不把 C 链接进 FL2 核心，不破坏独立 VIO 入口。
  - 为每个方案定义支持等级：`input-only`、`factor-export`、`factor-inject`、`standalone-vio`，不能把只显示轨迹称为闭环融合。
- **Acceptance Criteria Addressed**: AC-5, AC-6, AC-7
- **Test Requirements**:
  - `rule` TR-7.1: A/B/C 三个目标分别完成编译或记录精确的现有代码阻塞；各自至少一个快照转换测试通过，证明像素/点 ID/host stamp/外参不丢失。
  - `rule` TR-7.2: C 的独立 `super_livo_visual_c` 不依赖 fast_livo/Super-LIO 即可构建；其现有因子桥测试不回归。
  - `rule` TR-7.3: launch/配置明确每个组合的 LIO、VIO、注入开关和输出 topic；默认不开启未经回归的视觉修正。
- **Notes**: A/B 当前工作树有大量未提交改动，只新增 D 侧适配和必要的小型导出，不重写其 app；如无法在不修改这些文件的情况下接入，先记录阻塞并请求决定。

## Task 8: 统一组合 launch、实验 manifest 与对比输出
- **Status**: `in_progress`（compose 支持 visual=a|b|c；TUM 记录与 summary.json/md 已实现；长序列对比报告未完成）
- **Priority**: medium
- **Depends On**: Task 6, Task 7
- **Description**:
  - 在 D 提供组合 launch/脚本：FL2 standalone、FL2 split、Super-LIO+FL2 VIO、Super-LIO+A、Super-LIO+B、Super-LIO+C；允许只运行独立 C VIO。
  - 统一 ROS_DOMAIN_ID、QoS、时钟偏移、输入/输出 topic、CPU 限制和输出目录；禁止使用全局 pkill，只清理本任务记录的 PID。
  - 每次运行生成 manifest：代码版本、参数/标定文件哈希、拓扑、接口类型、map_mode、外参/时间约定、注入开关和构建类型。
  - 输出轨迹、帧数、因子接受/拒绝、延迟和丢弃统计；复用现有 evo/对比工具，不新增“精度改善”结论。
- **Acceptance Criteria Addressed**: AC-1, AC-7, AC-8
- **Test Requirements**:
  - `rule` TR-8.1: 所有 launch 通过 XML/Python 语法检查，参数文件可解析；互斥组合和必需参数缺失时启动前报错。
  - `rubric` TR-8.2: 用一次示例 dry-run 或短 bag 生成完整 manifest，信息完整度 scale 1–5，threshold >= 4。
- **Notes**: 实验脚本不得在运行中编辑自身；不自动下载大数据集。

## Task 9: 全量构建、回归、差异审查与交付说明
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 8
- **Description**:
  - 以 Release 构建相关包，运行新增测试及受影响的既有测试；对无法运行的真机长序列/性能项目明确标注未验证。
  - 审查 fork、Super-LIO、A/B/C 和主仓库的逐文件差异，隔离其他 agent 的既有修改；更新 D/README 的构建、运行、支持矩阵、限制和迁移说明。
  - 检查没有意外修改子模块指针、没有暂存/提交、没有生成产物进入版本控制。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-4, AC-5, AC-6, AC-7, AC-8
- **Test Requirements**:
  - `rule` TR-9.1: 构建与测试命令、退出码和日志路径完整记录；所有 rule 型 AC 有通过证据，或对应阻塞项有用户可见说明。
  - `rule` TR-9.2: `git diff --name-only` 与本任务清单一致；不存在其他实验文件的删除/回滚，未跟踪构建/数据产物不纳入交付。
  - `rubric` TR-9.3: 交付说明能否让实验者正确选择组合并理解等价边界；scale 1–5；1=无法复现，3=能启动但限制不清，5=步骤、支持矩阵、已知限制和对比口径完整；threshold >= 4。
- **Notes**: 实现者自检后进入独立 Review；`review.md` 仅在队列清空后的 Review 阶段创建。

## 最终复审与验证补充（2026-12-06）

- 复审四项均已落地并重新编译：C `quality=-1` 按未评估保留中性权重；
  B/C 真实快照宏 `VFA_HAS_B=1`、`VFA_HAS_C=1` 均进入编译参数；
  `pose_is`/`extrinsic`/`topics` 从节点根读取且与 `split` 配置层级分离；
  Super-LIO/ROS/FL2 帧均携带 `T_il`，VIO 同步 `Rli/Pli/Rci/Pci` 与
  `Jdphi_dR/Jdp_dR`，不再只更新局部变量。
- 额外修正：6D 位姿更新的迭代回调补 `r=H*residual`；不把
  `state_propagat` 覆盖为传播位姿；重投影最终有效点数执行消息声明的
  `min_observations`；信息上限同步作用于 `UpdateObserveFull` 的白化行；
  C host 历史最早时间检查只针对候选有效点。
- 最终 `bash /tmp/d_final_build.sh` 退出码 0，四个 D 包构建通过，
  `test_split_types`、`test_visual_adapters`（输出 `synthetic A+B+C`）、
  `test_esKF_pose_adapter` 通过；`test_eskf_update_direction` 另行通过。
- 最终 FL2 短 bag：`ROS_DOMAIN_ID=116 OUT=/tmp/fl2_split_review_final
  run_split_bag.sh 35` 退出码 0；LIO 日志序列号至 350，VIO processed=92，
  no_points=0、bad_image=0、out_of_range=0。manifest 改为记录最后序列号/
  计数，不再把限频日志行数当作帧数。
- Super-LIO 短 bag：首次未加 QoS 时桥输出 666 帧但 VIO 无图像；改用与 FL2
  相同的 `replay_qos.yaml` 后，`/tmp/fl2_super_vio_qos_check` 中桥最终
  frames=694，VIO processed=565，no_pose=16、no_points=0、bad_image=0。
  该差异只证明回放 QoS 必须显式配置，不解释为算法退化。
- 仍未完成：VIO 停止/恢复故障注入、A/B/C 主 app 在线发布与一键闭环、
  统一轨迹/延迟报告、Super-LIO 因子注入实 bag 闭环、长序列与精度对比。
  因此 Task 4/7/8 保持 `in_progress`，不能宣称全部 AC 已完成。

## 本轮验证记录（2026-12-06）

- 构建：`bash /tmp/d_final_build.sh` 退出码 0；四个 D 包 Release 构建通过，
  `test_split_types`、`test_visual_adapters`、`test_esKF_pose_adapter` 通过；
  `test_eskf_update_direction` 另行通过。B/C 真实快照头文件均已启用。
- FL2 bag：`ROS_DOMAIN_ID=115 OUT=/tmp/fl2_split_final_recheck2 bash .../run_split_bag.sh 30`
  退出码 0；LIO 最终 frame=407，VIO 最后 processed=99（提前结束回放后的计数），
  无帧拒绝、非有限外参或崩溃。较早的完整 35 s 回归为 LIO 415、VIO 319。
- ROS 组合：`lio_source:=ros` 启动确认读取 `pose_is=robo`、`extrinsic` 与
  `topics`，VIO 订阅同一 `frame_topic`。
- Super-LIO：`/tmp/d_super_vio_smoke.sh` 退出码 0；修复单线程执行器问题后，
  `/tmp/fl2_super_vio_check/super.log` 记录 frames=651，VIO processed=509。
  该验证使用同一 banner4 bag、默认 `livox_360.yaml` 与显式图像偏移；
  有大间隔 no-pose 丢弃，未做轨迹精度或视觉注入评估。
- 复现：README 已补充 `ws/src` 不入库时四个拆分包的符号链接与 colcon 构建命令。
- 复审修复：LIO 保持原 LIVO 图像切包时刻，frame.image_time 使用 m.lio_time；
  VIO 按 image_time 精确匹配，不再吸附扫描尾；曝光 tau 与协方差 index 6
  不被 LIO 帧覆盖。为避免双原始图像流阻塞，VIO 向 `/lio/fl2/image_time`
  转发轻量时间戳，LIO 不再订阅第二份图像。2026-12-06 最终 2× bag 回归
  `/tmp/fl2_split_time_bypass`：LIO frame=439，VIO processed=161（35 s
  timeout 结束，非完整 93 s bag），no_pose=12、no_points=0、bad_image=0。
- 未执行：VIO 停止后的 LIO 连续性/恢复故障注入、A/B/C app 在线发布、
  Super-LIO 因子注入闭环、C 独立包全量既有测试、长序列与精度对比。

## 2026-12-06 收尾复测（B 产出、异常门控、统计）

- B 时间偏移：D 侧 B 导出器原先在提交图像前减一次 `img_time_offset`，而 B
  `processVisualFrame` 内部还会加一次，导致 `t_pose` 落到约 1.384e9 的错误
  时钟域、`mailbox_pushed=0`。已改为与 B app 一致，提交原始 header。
  `/tmp/fl2_online_b`：`published=507`、`mailbox_pushed=507`，桥收到 512；
  `/tmp/fl2_b_inject`：`published=665`，桥收到 635。未修改 B 源码或主 app。
- 因子去重/门控：发现 stale/frame_mismatch 在 sequence 去重前返回，同一旧因子
  会在每个后续 LIO 帧重复计数并刷 CSV。已调整为拒绝路径也只消费一次；未来
  时间戳因子不消费，等 LIO 追上后重试。`nonfinite`、`stale`、`wrong-frame`
  各只产生一条对应 trace；`zero-pose`、`translation-pose` 均 `applied=1`，
  重复发布没有二次注入，无 NaN/崩溃。
- B 真实重投影注入：`/tmp/fl2_b_inject`（`inject=true`，
  `only_source=b-world-points`，0.2 s 新鲜度门控）最终 stats frames=775、
  factor received=635、applied=203、rejected=11、stale=309、duplicate=250；
  CSV 为 applied=205、rejected=11、stale=333（含停止前最后一轮），无崩溃或
  非有限状态日志。大量 stale 与 B 异步处理时延/时间戳口径有关，因此只能证明
  “真实因子可进入 ESKF 且被门控”，不能证明精度改善或实时性合格。
- 统计：`summarize_run.py` 增加 duplicate/filtered 及扁平字段；B run 的
  summary.json/md 已生成。四个核心测试在最终桥修改后再次全部通过。
- FL2 回归：短时间 bag 多次在首帧前超时；延长到 170 s 的
  `/tmp/fl2_split_full_after_fix16` 中 LIO frame=18、VIO processed=6。
  首条传感器回调延迟约 40–90 s，原因未完全定位；200000/200 深度独立 Python
  IMU 订阅分别收到 3232/3239 条，Livox CustomMsg 订阅分别收到 361/375 帧
  （首包约 4.7 s），未支持“QoS 深度导致收不到”的假设，故未改 fork 订阅队列。
  VIO 故障复测随后完成：
  - `/tmp/fl2_lio_no_vio`：VIO 从未启动，真实 bag 下 LIO 30 s 内从 273 帧
    增至 456 帧（+183）。
  - `/tmp/fl2_fault_real2`：LIO 稳定到 130 帧后启动 VIO，杀掉 VIO 的 15 s
    内 LIO 从 130 增至 208；最终到 297。该次重启窗口内未等到 processed>0，
    因此不把它计为真实图像恢复成功。
  - `/tmp/fl2_fault_real`：首次启动的 VIO 处理真实图像 processed=1，杀掉并
    重启后的 VIO 也 processed=1；LIO 最终到 40。
  - `/tmp/fl2_synth_fault`：有界历史 + 20 张旧图的确定性合成测试得到
    stale=1、out_of_range=21、fresh_frame=1、recovered=1，新图继续处理，
    no_points=0、无崩溃。合成输入只证明队列/状态机，不证明视觉精度。
  综上，TR-4.2 的“LIO 独立续帧、旧图不钳制、恢复后处理新图”分别取得证据；
  但真实 bag 的 VIO 重启恢复样本很少，仍需长序列复测。Task 4 标为完成，
  不代表完整 bag 或性能验收完成。
- A 真实主 app 仍由其他 agent 维护，本任务未改动；C 曾有 published=7、桥
  received=7，随后 C 自身跟踪失败。长序列、真值 ATE、Super-LIO 轨迹对比和
  精度结论仍未完成，Task 7/8/9 不提前关闭。
