# C 图像端与 Super-LIO 直接视觉紧耦合 - 实施计划

## Task 1: 固定接口边界与当前 Super-LIO API
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 只读盘点 visual_c 的位姿/地标/前端观测、DM-VIO 输出格式和当前 Super-LIO
    的外部观测/ESKF 接口。
  - 明确时间域、T_wi/T_wc/T_wl、IMU—相机—LiDAR 外参、尺度与坐标系约定。
  - 确定第一版直接因子类型及最小侵入点；若需修改子模块，列出独立提交边界。
- **Acceptance Criteria Addressed**: AC-1, AC-3, AC-7
- **Test Requirements**:
  - `rule` TR-1.1: 形成接口表和坐标变换数值检查，至少用一组真实姿态验证
    `T_wc=T_wi*T_ic` 与 `T_wl=T_wi*T_il` 的方向和外参逆变换。
  - `rule` TR-1.2: `git diff` 确认没有覆盖 A/B 其他 agent 的未提交实现。
- **Notes**: 不依赖其他工作树中未提交的 Super-LIO API；如现有接口不足，先做
  独立、默认关闭的观测入口。
- **Completion Evidence** (2026-12-06):
  - 接口表：visual_c `PoseSample{stamp,T_w_i,initialized}` 与 `Landmark{host,
    bearing,rho,obs.uv,...}`；DM-VIO 离线 TUM/`resultScaled.txt` 仅作轨迹基准；
    Super-LIO 已提交 `ExternalObserve()` 与 `UpdateObserveFull()` 可复用，
    未提交的 `IterativePoseObservation` 明确不属于 C 的依赖。
  - 坐标：`T_AB` 将 B 点变换到 A；`T_wc=T_wi*T_ic=T_wl*T_lc`，
    `T_wl=T_wi*T_il`。visual_c 的 `header+0.1s` 是与 LIO/点云配对的有效
    图像时间（物理曝光中点语义未独立证实）；DM-VIO 输出保留其 header/IMU
    时间轴，评测时不机械加 0.1s。在线因子必须逐源记录时间域并实测外推。
    `~/p2_tmp/c_verify_extrinsics.py` 对真实外参闭环、合成姿态和逆变换检查通过，
    结果同时保存于本 spec 的 `evidence/extrinsics_verified.json`；T_ic 与
    visual_c YAML 最大差 9.4e-7。
  - 第一版因子：visual_c 活跃地标的 host-KF/逆深度支撑的稀疏重投影残差，
    在当前相机观测上计算像素残差；不把 VIO 轨迹位姿当绝对观测，不使用
    DM-VIO 错误尺度。现有 `photoAccumulate` 虽已提交，但 `setCameraParams`
    无调用且依赖 LiDAR 点作锚，第一版不启用；后续如需复用须单独接线验证。
  - 最小侵入：优先在 C 适配层实现因子与门控，通过已提交的默认空
    `ExternalObserve()`/`UpdateObserveFull()` 或独立新增的 C 专用入口接入；
    不改写 B 的未提交全局钩子。
  - TR-1.1: pass（上述脚本与 JSON）。
  - TR-1.2: pass（2026-12-06 `git status` 记录主树 A/B/config 改动及子模块
    ESKF/super_lio 3 个未提交文件；本任务截至目前仅改 `.trae/specs`，未覆盖、
    未暂存、未提交这些文件）。

## Task 2: 统一图像快照与 DM-VIO/visual_c 适配器
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 在 C 或独立桥接包定义统一快照 schema：时间、T_wi/T_wc、有效状态、尺度、
    跟踪质量、协方差/门控字段、来源与可选地标观测。
  - 将现有 DM-VIO `resultScaled/result.txt`、图像位姿及后续可用 ROS2 输出适配
    到该 schema；为 visual_c 增加同样的导出。
  - 保留原始轨迹，不把全局对齐写入在线状态。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-7
- **Test Requirements**:
  - `rule` TR-2.1: 用同一组合成 TUM/状态样本测试乱序、缺字段、NaN、重复时间戳、
    坐标与四元数顺序，适配器行为明确且测试通过。
  - `rule` TR-2.2: DM-VIO 与 visual_c 各生成一份可解析的真实数据快照，来源和
    原始文件路径可追溯。
- **Completion Evidence** (2026-12-06):
  - 新增 `tools/c_image_snapshot.py`（schema `c-image-snapshot/v1`）：逐样本
    stamp/valid/reason/source_line、T_wi/T_wc、p/q；来源路径、SHA-256、版本、
    输入位姿帧；外参、时间偏移、尺度状态和未对齐声明；覆盖与诊断计数。
  - 新增 `tools/test_c_image_snapshot.py`。`python3 -m unittest -v
    tools.test_c_image_snapshot` 4/4 通过，覆盖 TUM 四元数 xyzw、DM-VIO
    T_wc→T_wi、visual_c T_wi→T_wc、同一物理位姿跨适配器一致、乱序、重复
    时间戳、缺字段、NaN、零/非单位四元数、时间偏移和非法外参。
  - TR-2.1: pass（同上）。
  - TR-2.2: pass。真实输出：
    `~/p2_tmp/c_snapshots/visual_c_i29check.json`（1162/1162 valid，源
    `odom_i29check.tum`）与 `~/p2_tmp/c_snapshots/dmvio_retail_run1_metric.json`
    （1237/1237 valid，源 `resultScaled.txt`，DM-VIO commit e306328）。
    两者均有输入 SHA-256；DM-VIO scale=invalid，原因记录 2316m vs 66.7m。

## Task 3: 同口径图像端能力评测
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 统一 evo/局部 RPE、有效帧覆盖、初始化、尺度、旋转 HF、曝光时刻位姿插值和
    固定视角投影指标。
  - 对 DM-VIO 与 visual_c 使用相同时间同步和对齐口径，分别报告全局与分段结果；
    对 DM-VIO 尺度失败和 BSW 崩溃保留显式结论。
  - 选定允许进入直接因子的观测状态与局部门限，不使用全局 Sim3 作为在线输入。
- **Acceptance Criteria Addressed**: AC-2, AC-6
- **Test Requirements**:
  - `rule` TR-3.1: 指标脚本对已知合成轨迹的平移/旋转误差可复现，四元数顺序和
    时间差通过回归。
  - `rubric` TR-3.2: 诊断完整性；scale 1–5；1=仅 APE，3=轨迹+跟踪，5=覆盖/
    尺度/曝光/投影/分段与失效原因齐全；threshold >= 4；证据为报告和逐帧 CSV。
- **Completion Evidence** (2026-12-06):
  - 新增 `tools/c_evaluate_snapshots.py` 与 `tools/test_c_evaluate_snapshots.py`；
    合成轨迹覆盖时间插值、禁止外推、已知 SE3 相对运动、参考 T_wi/T_wl 和相机后方点，
    3/3 通过；与快照测试合计 8/8 通过。
  - 真实报告 `~/p2_tmp/c_eval_unified/summary.json`、`<name>_pairs.csv`、
    `<name>_aligned.tum` 和 30s 分段指标。参考为同 bag Super-LIO，非独立 GT。
    最终参考帧按 Retail 旧轨迹/纹理台架实证为 T_wl；`T_wi=T_wl*T_il`。
  - 时间修正：DM-VIO `resultScaled.txt` 源码确认已是 T_wi，且输出时间沿用
    header/IMU 时间轴，评测不机械加 0.1s；visual_c 已是有效配对时间。
    `header+0.1` 的物理曝光中点语义仍未独立证实。
  - 同口径结果（关联时刻参考插值、Sim3 仅诊断）：
    visual_c：1162 输出/1130 关联，APE Sim3 RMSE 4.875m、SE3 8.67m、
    RPE_t1 0.623m、RPE_rot1 mean 1.095°、HF std 0.323°、path ratio 1.94；
    DM-VIO：1237/1205，APE Sim3 9.122m、SE3 664.1m、RPE_t1 0.595m、
    RPE_rot1 mean 0.255°、HF std 0.142°、path ratio 34.7，scale=invalid。
  - visual_c 跟踪日志：frames=1355，track_ok=946（其中 IMU 主导 612）、
    fail=300、kf=98；TUM 仅从 bootstrap 成功后开始，缺失段显式视为未输出而非
    成功跟踪。BSW 崩溃/大面积失败结论保留在 ITERATION_LOG Iteration 5。
  - 固定视角：使用 `~/p2_tmp/texture_bench/cont01/f_*.txt` 的同帧世界点与
    T_wc_lio，LIO 投影链验证 `T_wc=T_wl*T_lc`（约 3mm 平移差）。
    10 个代表视角中两估计器均无 >=30 个共同可见点，报告显式标为
    `insufficient_common_points/outside_time_range`，不把空统计当零误差。
  - **TR-3.1: pass**（合成轨迹/四元数/时间差回归）。
  - **TR-3.2: 5/5**。理由：覆盖、初始化/跟踪、尺度、SE3/Sim3、局部平移/旋转、
    HF、30s 分段、时间域与固定视角失败原因齐全；限制是参考非独立真值、
    投影仅几何一致性。历史 Iteration 5 中“DM-VIO HF 0.149°”系把 mean 误标为
    HF，本次已复算并在 Task 8 文档更正；其真实 HF 约 0.142°（同口径插值）。

## Task 4: 直接视觉因子与数值回归
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1, Task 3
- **Description**:
  - 根据 Task 1 的结论实现最小直接视觉残差：优先复用 visual_c 已有地标/patch
    观测；若采用 2D-3D 重投影，明确深度来源和尺度边界。
  - 实现外点门控、观测新鲜度、尺度有效性、限幅和失败原因统计。
  - 为残差和雅可比建立合成数据数值差分测试。
- **Acceptance Criteria Addressed**: AC-3, AC-4
- **Test Requirements**:
  - `rule` TR-4.1: 正常点的解析雅可比与中心差分最大相对误差 <=1e-3（近零分量
    使用绝对误差 1e-6），覆盖至少 3 组姿态/深度。
  - `rule` TR-4.2: 相机后方、NaN、超龄、尺度无效和大残差外点均被拒绝，且有
    对应计数。
- **Completion Evidence** (2026-12-06):
  - 新增 `factor/reprojection_factor.hpp`：host 相机单位射线 + rho → host LIO
    世界点 → 当前相机投影；不依赖 visual_c 世界 Sim3，不含 GPL 代码。
  - 新增 `factor/factor_mailbox.hpp`、`bridge/lio_factor_bridge.hpp`：有界最新
    快照、LIO 位姿历史插值、尺度/新鲜度/质量/深度/后方/出界/大残差门控、
    Huber、信息上限与确定性抽稀。
  - ESKF 坐标：旋转为右扰动；位置误差是世界系加性，bridge 将体扰动平移
    Jacobian 右乘 `R_wi^T` 后写入 18 列 H；其余状态列保持 0。
  - `test_reprojection_factor.cpp` 2 用例通过：3 组姿态/深度（rho=2,8,20m）
    全部 6 列中心差分满足 abs<=1e-6 或 rel<=1e-3；所有异常原因及计数通过。
  - `test_lio_factor_bridge.cpp` 3 用例通过：host 插值边界/乱序、关闭或点数
    不足零更新、20 点零残差时 b≈0 且 H 仅落在状态 0..5。
  - TR-4.1/TR-4.2: pass（上述 5 个 C++ 用例；命令为直接运行 Release 测试二进制）。
  - 遗留：全量 `colcon test` 中既有 `test_init_aligner.RecoversScaleGravityBias`
    仍失败（r.s≈0.9996 vs 2），与本次因子改动无关，未修改初始化代码。

## Task 5: Super-LIO 观测入口与默认关闭回退
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 4
- **Description**:
  - 在 Super-LIO 最小新增独立视觉观测 API/参数，不改变无观测时的预测和更新。
  - 将 C 快照或因子转换为 Super-LIO 可消费的观测；与主状态的坐标系、时间和
    外参显式对齐。
  - 视觉队列有界，超时/求解失败时不阻塞 LIO；记录接受、拒绝、耗时和回退。
- **Acceptance Criteria Addressed**: AC-4, AC-5, AC-7
- **Test Requirements**:
  - `rule` TR-5.1: 关闭视觉时固定短包的位姿输出与基线一致（允许浮点文件容差
    1e-6），且无视觉线程副作用。
  - `rule` TR-5.2: 故障注入（空输入、乱序、超时、求解异常）下 LIO 持续输出，
    进程不崩溃，日志出现明确回退原因。
- **Completion Evidence** (2026-12-06):
  - 未修改 Super-LIO 求解器或 ESKF 算法；仅在 `ROSWrapper.h` 新增离线 IMU/Livox
    消息转发。C bridge 使用已提交 `ExternalObserve()` 和 `UpdateObserveFull()`。
  - 默认 `c.inject=false`：不创建 visual_c、不订阅图像/IMU、不建立 mailbox；
    `onLioOutput` 不写 host 历史，`ExternalObserve` 立即返回。TUM 仅在显式
    `c.tum_path` 时记录。
  - 离线固定输入：off0/off1 均 1317 帧，TUM SHA-256 完全一致，满足 1e-6 容差
    （实际为 0）；TR-5.1 pass。
  - 全量 inj_full0 正常退出、1317 帧、1 次 LOST（与 off0 同），25 次更新、
    1867 因子；空快照/陈旧/后方/出界/大残差/host 缺失均有计数。
  - `test_eskf_update` 3/3 通过：零残差零位姿变化、平移和旋转真实投影残差在
    ESKF 中朝减小误差方向更新。
  - TR-5.2: pass（2026-12-06，修正此前误标）。此前名为 `fault_empty` 的组实际
    喂入 1355 图并发生 25 次更新，不是空输入，故未用于零差异判定。新
    `noimg` 组 `c.enable_visual=true,c.inject=false,c.offline_images=false`：
    1317 帧正常输出、RC=0、无崩溃，`push=0 empty=1317 updates=0`，日志有
    `no fresh visual snapshot; pure-LIO fallback`，TUM SHA-256 与 off0/off1/off2
    完全相同（`be39b903…ae78af26`）。`off2` 再次复现该哈希。
    快照回调按时间窗丢弃的 `outage_shadow`：RC=0、1317 帧，
    `outage=8 recovered=8 post_recovery_updates=3`；另一次全量 shadow 为
    `outage=27 recovered=27 post_recovery_updates=10`，恢复后只接受通过
    0.20s 新鲜度、host 和投影门控的因子。乱序由历史/门控单测覆盖；非有限
    H/维度非法由 `UpdateObserveFull` 拒绝路径覆盖。

## Task 6: visual_c 独立 VIO 导出与在线桥接
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2, Task 5
- **Description**:
  - 将 visual_c 内部有效地标/光度观测接到统一输出或进程内桥接，保持其独立
    包不链接 Super-LIO。
  - 若采用进程内耦合，另建适配层而不是让 visual_c 反向依赖 Super-LIO；若采用
    ROS2 桥接，定义 QoS、时间戳和消息版本。
  - 外部 DM-VIO 若不能提供实时因子，仅保留离线基准适配器并明确范围。
- **Acceptance Criteria Addressed**: AC-1, AC-5, AC-7
- **Test Requirements**:
  - `rule` TR-6.1: 不启动 Super-LIO 时 visual_c 独立完成测试包并输出 TUM/快照。
  - `rule` TR-6.2: 桥接断流超过阈值后 Super-LIO 自动回退，恢复后只接受新鲜且
    通过门控的观测。
- **Completion Evidence** (2026-12-06):
  - visual_c 包仍不链接 `super_lio`；新增进程内 `FactorCallback` 仅传统一
    `FactorSnapshot`。bridge 另建适配层，DM-VIO 保持外部离线基准/GPL 边界。
  - 新增 `c.enable_visual` 与 `c.inject` 三级模式：`off` 不创建 visual_c；
    `shadow` 运行 VIO、组装并门控因子但不调用 ESKF 更新；`inject` 才写入。
    因子回调有界邮箱只保留最新快照；离线模式固定 Ceres/Eigen/OpenCV 线程。
  - TR-6.1: pass。`standalone_vc` 不启动 Super-LIO，直接运行 `visual_c_app`，
    RC=0，输出 1162 帧 TUM、跟踪诊断和地标 PCD；统一适配器生成
    `standalone_vc/snapshot.json`，1162/1162 valid，输入与输出路径可追溯。
  - TR-6.2: pass。`noimg` 全程无快照仍输出 1317 帧且轨迹逐位等于纯 LIO；
    `outage_shadow` 与最终 `shadow_fixed` 记录 outage/recovered 事件及
    `first fresh gated update after recovery`，恢复后的候选仍须通过新鲜度、
    host 插值、尺度/深度/出界/80px 残差和最少 20 点门控；无界队列不存在。
  - 可诊断性：最终日志含 push/consume/overwrite/updates/shadow_updates/
    empty/stale/used、拒绝原因、build/update 总耗时与最大 build 耗时、
    snapshot age、outage/recovery 和配对残差。最终两次 shadow 因子 CSV
    （各 6832 行）SHA-256 完全相同 `ed866a39…3975c63`；两次最终 inject
    TUM 也完全相同。

## Task 7: Retail 直接耦合 A/B 与重复验证
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 6
- **Description**:
  - 固定 CPU/DDS/输出目录，先跑短段和故障注入，再跑全段；保存纯 LIO、视觉门控
    只记录、视觉修正开启三组结果。
  - 比较曝光时刻投影、局部 RPE、APE/终点、LOST、排队超时、视觉耗时和覆盖。
  - 对有效配置做至少两次重复；若结果分叉，先定位时序/线程差异，不挑选最好一次。
- **Acceptance Criteria Addressed**: AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-7.1: 每次完整运行有正常退出或明确的外部依赖失败记录；无新增崩溃、
    死锁和无界队列，LOST 不增加。
  - `rubric` TR-7.2: 耦合净收益；scale 1–5；anchors 按 AC-6；threshold >= 4；
    证据为多段指标、overlay、重复跑批和轨迹健康日志。
- **Completion Evidence** (2026-12-06):
  - TR-7.1: pass。off2/noimg/shadow_fixed*/inj_fixed0/1 均 RC=0、
    1317 帧、无新增崩溃/死锁；off 与 inject 均 1 次 LOST 进入/退出。在线
    0.5× smoke 完成回放、1312 帧、1 次 LOST、无 Check failed/queue-drop，
    但仅 7 次更新且有 13 次 outage，明确不作为收益证据。
  - 重复（最终一致性修复后）：off0/off1/off2/noimg TUM 哈希 `be39b903…`；
    shadow_fixed/1 因子 CSV 逐字节一致 `ed866a39…`；inj_fixed0/1 TUM 均为
    `0c7a9525…`。离线固定输入、CPU 8,9、单线程数值库。
  - 最终修复：rot_gated、translation_gated、imu_dominant 帧的像素与替换后
    位姿不一致，禁止导出为因子；每点 quality 无真实值时改为 -1（未知），
    不再恒填 1.0。此前 10888 行因子及 `393a6a15…` 注入结果标为修复前历史，
    不作为最终结论。
  - TR-7.2: **3/5，未达 threshold>=4，Task 7 不标 completed**。最终证据
    `~/p2_tmp/c_lio_offline/ab_summary_fixed.json` 与 ITERATION_LOG Iteration 34：
    最大轨迹差 0.044193m/0.184674°，终点差 1.32mm/0.00634°；
    1s RPE_t 0.019524→0.021369m、RPE_rot 0.072018→0.074362°；
    0.5s/2s RPE 也增加；APE Sim3/SE3 0.032965/0.056369→0.034158/0.061138m；
    固定 host 投影 RMSE 28.052→28.269px（+0.218px），P90 52.878→50.700px，
    0–30/30–60/120–150s 改善、60–90s 29.833→32.896px；终点误差
    0.060781→0.059515m（1.27mm）。配对残差 33.039→29.484px，证明更新生效
    但局部轨迹与总体指标没有稳定净收益。持久化汇总：
    `.trae/specs/c-dmvio-livo-tight-coupling/evidence/ab_summary_fixed.json`
    （原始 TUM/因子 CSV 仍在 `~/p2_tmp/c_lio_offline`，未提交）。
  - 未通过项的后续方向：先解决 visual_c 有效观测覆盖/局部运动与 LIO 不一致，
    而非调大权重、放宽门限或挑选最好一次。若要求 AC-6 必须通过，需要新的
    算法修复与新一轮全量 A/B；当前不能宣称净收益。

## Task 8: 文档、最小提交与独立审查
- **Status**: `in_progress`
- **Priority**: medium
- **Depends On**: Task 7
- **Description**:
  - 更新 C 的 README/ITERATION_LOG，记录接口、复现命令、正面和负面结果及许可
    边界。
  - 精确暂存本任务文件；如修改 Super-LIO 子模块，先提交/审查子模块，再提交主仓
    指针，避免带入第三方或其他 agent 改动。
  - 队列清空后进入独立 Review，按失败项修复并复测。
- **Acceptance Criteria Addressed**: AC-7
- **Test Requirements**:
  - `rule` TR-8.1: 干净构建与相关测试通过；暂存清单不含 A/B 其他文件、DM-VIO
    GPL 源码、数据和临时 PCD；推送前 fetch 确认可快进。
  - `rule` TR-8.2: Iteration 日志包含配置、指标、限制、复现命令和提交哈希。
- **Completion Evidence（进行中，非最终完成）** (2026-12-06):
  - TR-8.1 已满足构建/隔离/推送部分：`b534aee` 源码在
    `~/p2_tmp/c_clean_final/{build,install}` 全新 Release 构建成功；
    `test_reprojection_factor` 2/2、`test_lio_factor_bridge` 3/3、
    `test_eskf_update` 3/3 通过，Python 8/8 通过。暂存清单经禁止路径检查，
    不含 A/B/D、colorizer、`config/retail_lio.yaml`、GPL 源码、bag/PCD；
    子模块与主仓均 fetch 后快进推送。
  - TR-8.2 已满足：ITERATION_LOG Iteration 33–34 记录配置、最终指标、限制、
    复现命令、提交哈希和 AC-6 未达标结论；最终 A/B 与外参 JSON 存于
    `evidence/`。
  - 尚未满足整体完成条件：Task 7 的 TR-7.2 仅 3/5，队列未 drain，不能进入
    最终独立 Review/pass；等待用户决定继续修复或批准取消“净收益达标”收尾。
