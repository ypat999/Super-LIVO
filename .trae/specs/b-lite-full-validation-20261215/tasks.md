# B-Lite 完整对照、真值评估、退化分析与重建验证 - 实施计划

## Task 1: 实验存储、版本冻结与矩阵编排
- **Status**: `AC1_completed_FR1_provenance_partially_limited`
- **Priority**: high
- **Depends On**: None
- **Evidence (2026-12-16)**: 正式批次为 `runs_img01/`，15/15 valid；`experiment_audit_img01.json`、`protocol_attestation_img01.json`。`runs/` 是 img_time_offset=0.0 的废弃批次，保留但不用于正式结论；`failed_runs/` 与诊断崩溃目录同样保留。冻结 app/LIO 哈希和运行时事故记录在 `version/`、`runtime_integrity_incident.json`。**FR-1 来源链部分受限**：11/15 正式 run 的 `binary_evidence.core=null`，不能倒填历史哈希；仅 NTU 3 个和 `retail_photo_r2` 有正式 core 哈希，见 `metrics/core_binary_provenance_review.json`。最终当前源码/嵌套 diff/未跟踪 B-Lite 副本在 `version/final_source_snapshot/` 及后续收尾快照，不冒充 formal app 的历史源码证明。
- **Description**:
  - 在 C 盘创建本次专用实验区，在 `/home/ywj/slam_data/output/b_lite_20261214/full_validation_20261215/` 建立指向该实验区的 WSL 目录入口；不删除旧 run，不改其他任务目录。
  - 保存当前源码差异清单、最终 B-Lite/Super-LIO 哈希、ROS 环境、bag 信息、磁盘容量和进程约束。
  - 建立统一三臂运行脚本与 manifest：`off/geometry/photo`、重复序号、数据集、窗口、PCD 开关、B4 导出、留出规则和审计命令。
  - 确保 domain 自动选择且 ≤230、不终止并行 A/relay、不执行 clean/revert/stage/commit。
- **Acceptance Criteria Addressed**: AC-1, AC-8
- **Test Requirements**:
  - `rule` TR-1.1: 实际写入测试证明 C 盘实验区和 WSL output 入口可读写，旧 run 数量/哈希不因准备过程改变；可用空间满足当前矩阵估算。
  - `rule` TR-1.2: dry-run 展开全部计划 run，三臂参数差异仅限声明的视觉开关/光度开关，重复与输出目录唯一，不存在覆盖旧 run 的命令。
  - `rule` TR-1.3: manifest 能记录每个 run 的源码/ELF/核心库哈希、bag 路径、配置、domain、CPU、开始结束状态及有效性。

## Task 2: NTU 接入、真值协议与评估器回归
- **Status**: `completed`
- **Evidence**: `tools/odom_vs_gt.py` 支持 JSON/逐样本/固定平移/RPE；评估器及可视化回归共 21 项通过（端点修正后以最新测试日志为准）。NTU 主口径统一为 1381 关联样本、83.545% 估计样本覆盖、150.788 s 评估区间；固定首时刻平移 +28.013349056 s，非优化时间标定。主口径包含 **1 个精确 GT 首样本（w=0，不是外推）和 1 个越过 GT 末端约 33.8 ms 的常量速度外推**；严格闭 GT bracket 保留精确端点、只拒绝该外侧外推，因此 n=1380。最新严格数值以 `metrics/ntu_ate_rpe_strict_bracket_img01.json` 为准，旧的 n=1379“内部 bracket”结果保留在历史日志但不再作为当前严格口径。主报告五段计数 `[279,277,275,276,274]`，合计 1381。无姿态真值，未计算姿态 ATE。
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 核对 `eee_03` 的 ROS2 话题类型、图像分辨率、IMU/LiDAR 时间域、官方 NTU.yaml、相机内参和 Rcl/Pcl；必要时为 B-Lite 增加显式 topic/参数文件，不修改 Bright/Retail 默认值。
  - 先跑 NTU 短 smoke，确认离线 reader 同时接收 `/os1_cloud_node1/points`、`/imu/imu`、`/left/image_raw`，图像 remap/K 和 source pose 传播合法。
  - 为 `tools/odom_vs_gt.py` 或其 B-Lite 评估封装增加可导入的 JSON 输出、逐样本误差、有效覆盖、SE(3) 变换和 10 s/30 s 平移 RPE；保持官方 ATE 协议不变。
  - 用合成轨迹验证棱镜旋转、0.1 s 关联缺测、Umeyama 方向和 RPE；明确 GT 姿态恒定，不输出姿态 ATE。
- **Acceptance Criteria Addressed**: AC-2
- **Test Requirements**:
  - `rule` TR-2.1: 合成 body 旋转下，棱镜位置等于 `p+R*t_prism`；包含 >0.1 s 真值空洞的样本被剔除，无尺度 SE(3) 对齐能恢复已知刚体变换。
  - `rule` TR-2.2: NTU smoke 的话题计数、图像尺寸、标定来源和时间偏移写入 run_info；若官方配置存在既定 lidar offset，则按记录恢复，不做扫描。
  - `rule` TR-2.3: 同一输入重复评估生成相同 ATE/RPE 数值和 JSON，评估结果包含 n、覆盖率、对齐变换、分段误差、IMU 旋转参照及“无姿态 GT”标志。

## Task 3: 几何/光度信息分解与后验建图契约
- **Status**: `completed`
- **Evidence**: 信息块列主序/闭合和零几何/零光度检查见 `metrics/b4_observability_img01.json`；映射坐标契约 CTest `mapping_coordinate_contract` 通过。六组同冻结 app/core/LIO 的 geometry/photo SHADOW 全部通过：`metrics/diagnostic_invariance.json`，整段 TUM 与全量 dense XYZ 逐值一致，且均有实际 SHADOW 行。Bright/Retail photo 与旧最终完整 run 的 runtime/TUM/PCD SHA 等价见 `metrics/full_legacy_equivalence_*.json`。边界：shadow 只证明不提交 ESKF 更新时的不变性，不证明视觉开启后的精度收益。
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 在 `PreparedVisualFrame`/information 审计中增加首次线性化的 `Lambda_V_geom6`、`Lambda_V_photo6`，保留合计 `H_pose`；不改变 H/r/R、筛选、迭代、曝光、回滚和状态更新。
  - 扩展 `information_frames.csv` 列并兼容旧表头分析脚本；校验 18 维到 6 维位姿块的提取与既有 B2.5 约定一致。
  - 增加数值/ESKF 回归：几何+光度闭合、仅几何 photo=0、仅光度 geom=0、关闭光度路径与原结果一致。
  - 修正旧 Task 4 与设计文档的建图描述，明确使用更新前 host 和已去畸变 body cloud；增加防止二次 delta/二次 host 变换的数值测试或可执行检查。
- **Acceptance Criteria Addressed**: AC-3, AC-4, AC-8
- **Test Requirements**:
  - `rule` TR-3.1: 合成观测下 `Lambda_V_total-(Lambda_V_geom+Lambda_V_photo)` 的相对 Frobenius 误差 <1e-10（近零矩阵使用声明的绝对容差），且与 H/r/R 直接重建一致。
  - `rule` TR-3.2: 全部既有 CTest 和新增回归通过；诊断开启/关闭的同一短窗 TUM、状态审计和 PCD 记录一致。
  - `rule` TR-3.3: 坐标测试证明 body 点只应用一次既定 delta/host 变换，地图 `p_w` 插入后固定且第 N 帧不可见；文档与实际代码路径一致。

## Task 4: 更新前后 Patch 投影与残差可视化
- **Status**: `completed_AC6_representative_three_dataset_sampled_exact_UV`
- **Evidence (2026-12-16 supplement)**: 新批次 `evidence_replay_20261216/patch/` 完成 Bright/Retail/NTU 全序列诊断，TUM 分别 660/1348/1653 行与正式 run 逐值一致，dense XYZ/RGBA 分别 14,665,863/28,606,587/19,374,018 点全部一致；每 30 帧写出 exact 样本审计。主图集为 `evidence_replay_20261216/visualizations/{bright_exact_full_uv3,retail_exact_full_uv3,ntu_exact_full_uv3}`，各 96 个真实 bag 图像面板、96 个具有有限 before/after 坐标的 exact UV、0 approximate，改善/恶化/越界/拒绝/回滚均覆盖。独立重算见 `metrics/patch_atlas_supplemental_audit_20261216.json`。首轮 `bright_exact_full_bag`、`retail_exact_full_bag2`、`ntu_exact_full_bag` 中部分“有审计记录但 UV 为空”的样本曾被误计为 exact，已由独立复审发现并修复；这些旧图集不再作为 AC-6 主证据。工具新增 Retail 类 bag 的 log/header 异时钟索引、完整 UV 筛选及回归；最终兼容两模块 25/25、`unittest discover -s tools -p 'test_*.py'` 33/33，另 body merge 报告绑定/source 区间回归 2/2。**边界**：不是逐帧逐 patch 的全量 UV 转储；诊断 app/core 哈希不同于 formal，虽完整轨迹/PCD 等价，仍不冒充 formal 原二进制的逐样本记录。Bright r2 早期采集器漏 maps，由同批其他诊断和显式 argv/YAML 支持但单独标 provenance 不完整。
- **Priority**: medium
- **Depends On**: Task 3
- **Description**:
  - 实现独立离线可视化工具，读取原图/去畸变图、TUM、帧审计、Patch 世界点、source/host/exposure 与相机参数，生成 before/after 同视角投影和残差标注。
  - 输出 manifest，关联 dataset、run、frame、image、anchor/source frame、uv before/after、深度、gain/bias、RMS、paired holdout、applied/rolled_back/rejection。
  - 支持按“改善、恶化、越界/拒绝、回滚”自动选择代表案例，同时保留固定抽样，避免只挑好看的帧。
  - 默认不在线写图；可视化过程只读，不改变 SLAM 输出。
- **Acceptance Criteria Addressed**: AC-6
- **Test Requirements**:
  - `rule` TR-4.1: 合成投影用例验证 uv、patch 边界和图像尺寸；生成图数量、manifest 行数和实际文件一一对应。
  - `rule` TR-4.2: 每个数据集至少覆盖改善和恶化案例，Bright/Retail 另含越界/拒绝案例，存在回滚帧时至少展示一个回滚案例；无法生成某类案例须说明原因。
  - `rule` TR-4.3: 对同一 run 开启/关闭可视化不改变 TUM、审计 CSV 或 PCD 哈希。

## Task 5: Bright/Retail 完整三臂重复回放与 PCD 审计
- **Status**: `completed`
- **Evidence**: Bright/Retail 各 6 个正式 run，加 NTU 3 个共 15/15 valid；同臂 r1/r2 TUM 位置差为 0，说明确定性重复而非独立统计方差。轨迹分歧、留出 SSE、回滚/拒绝和全量 PCD 审计见 `trajectory_behavior_comparison_img01.json`、`full_validation_summary.json`。主 PCD 点数与 dense 记录一致，评价体素不修改主 PCD。
- **Priority**: high
- **Depends On**: Task 2, Task 3, Task 4
- **Description**:
  - 冻结最终二进制后，串行执行 Bright/Retail 的 `off/geometry/photo` 完整回放，每臂至少两次有效重复；所有 run 导出 B4 information 和全量 XYZRGBA PCD。
  - `off` 使用同一离线喂包、LIO 配置和 PCD 输出路径语义；`geometry` 保留 KLT–LiDAR 更新并停止光度观测/建图；`photo` 保持最终权重、门限、地图预算和预注册留出规则。
  - 对每个 run 检查完整收包、轨迹覆盖、gap、四元数、异常日志、计数闭合、回滚、PCD 载荷、有限 XYZ、alpha 和点数。
  - 比较同臂重复、三臂同时间戳轨迹、状态增量、留出 SSE 和失败分类；不以轨迹差替代 ATE/RPE。
- **Acceptance Criteria Addressed**: AC-1, AC-7
- **Test Requirements**:
  - `rule` TR-5.1: Bright/Retail 每臂至少两个 PASS；无效/中断 run 明确标记并补跑，不进入收益统计。
  - `rule` TR-5.2: 每袋三臂使用相同 bag/标定/时间/点云处理，run_info 的差异仅为声明开关；重复轨迹差、最大 gap 和 PCD 哈希/差异均入 manifest。
  - `rule` TR-5.3: 主 PCD 全部通过重开审计，点数等于 dense 记录，alpha=255/0 之外无其他值，无体素降采样、空间合并或去重；评价缓存不得覆盖主 PCD。
  - `rubric` TR-5.4: 实验归因质量；scale 1-5；1=只给 APPLIED/轨迹差；3=有三臂但缺重复或失败分类；5=三臂、重复、留出、回滚、拒绝、覆盖和哈希均可追溯；threshold >=4；证据为矩阵 JSON 和报告。

## Task 6: NTU 完整三臂回放与 ATE/RPE
- **Status**: `completed`
- **Evidence**: `metrics/ntu_ate_rpe_img01.json`、逐样本 CSV、时间平移敏感性和 `visualizations/ntu_ate_rpe_img01.png`。位置 ATE RMSE：off 10.056139 m、geometry 10.055999 m、photo 10.055038 m；10 s/30 s aligned translational RPE 同文件。差异为毫米级，且误差和覆盖限制很大，不能宣称显著精度收益。
- **Priority**: high
- **Depends On**: Task 2, Task 3, Task 4
- **Description**:
  - 按 NTU 固定配置执行完整 `off/geometry/photo` 三臂，保存 TUM、information、审计、全量 PCD 和 IMU 参照评估所需轨迹。
  - 运行统一 Leica 杆臂补偿、0.1 s 关联、SE(3) 位置 ATE、10 s/30 s 平移 RPE 和 IMU 区间旋转 RPE；保存对齐矩阵、逐样本误差、覆盖率和图。
  - 检查估计/GT 时间重叠与轨迹覆盖；若只有部分区间可评估，同时报告全程完整性和实际评估区间，不把部分区间写成全程 ATE。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-7
- **Test Requirements**:
  - `rule` TR-6.1: NTU 三臂均完成完整 bag 或明确记录阻塞；PASS 条件按 AC-1 执行，任何跟踪/时间/覆盖失败不得被静默省略。
  - `rule` TR-6.2: 三臂 ATE/RPE 使用同一评估区间和协议，JSON 含 n、覆盖、SE(3) 变换、对齐后 ATE、分段误差、平移 RPE 和 IMU 旋转结果；可由保存的 TUM 独立重算。
  - `rule` TR-6.3: 报告明确区分位置 ATE、相对平移误差、IMU 参照旋转误差和 ON/OFF 轨迹差；无姿态 GT 的限制写入每项结论。

## Task 7: 当前光度 B4 弱方向分析与门控裁决
- **Status**: `completed`
- **Evidence**: `metrics/b4_observability_img01.json`、`metrics/b4_gate_decision_img01.json`、`metrics/b4_frames_img01/`。15 个正式 run 全部纳入；已分析帧 Bright geometry/photo=86/94、NTU=24/23、Retail=1930/1930，矩阵 mismatch=0。裁决 `NO_GO_NO_NEW_GATE_OR_WEIGHT_CHANGE`：Bright/NTU 联合覆盖稀疏，Retail 虽覆盖广但矩阵能量不证明独立信息或实际精度收益。未调权重/门限。审查后补做 `metrics/b4_associations_img01.json` 及每帧 `*_associations.csv`：TUM 速度/角速度、LiDAR 点数/条件数、Patch 接受/NIS/RMS/梯度、landmark 欧氏距离和 holdout 字段的 Spearman/三分位探索性关联。它们不是独立退化标签、光学深度真值或因果证据；geometry 的 photo 弱占比为 0，相关无定义。
- **Priority**: medium
- **Depends On**: Task 5, Task 6
- **Description**:
  - 复用 B2.5 的尺度、子空间和 P18 方法，解析每帧 Lambda_L、Lambda_V_geom、Lambda_V_photo、Lambda_V_total。
  - 分数据集/场景/运动状态统计弱子空间能量、弱强信息比、最小特征值和位姿方差变化；关联 Patch 覆盖、拒绝、深度和退化标志。
  - 检查当前光度是否提供独立可信的弱方向信息，形成 gate enable/disable/no-go 裁决；证据不足时不实现启发式加权。
  - 若证据明确支持最小门控，只提交独立最小改动及回归，不扫描权重；否则保持代码不变并记录原因。
- **Acceptance Criteria Addressed**: AC-3, AC-7
- **Test Requirements**:
  - `rule` TR-7.1: 汇总帧数与有效 information 帧数一致，缺失/无效矩阵逐帧计数；所有比例和方差使用固定 L=1 m 与强弱各三维定义。
  - `rule` TR-7.2: Bright/Retail/NTU 均有可复核结果或明确的数据不足原因；几何/光度/合计的闭合误差和 B2.5 口径差异有记录。
  - `rubric` TR-7.3: 裁决质量；scale 1-5；1=仅凭弱方向比例调权；3=有投影但忽略相关性和覆盖；5=区分信息投影/统计独立/实际增益，给出可执行 go/no-go；threshold >=4。

## Task 8: B5 最终轨迹重建、扰动和地图代理指标
- **Status**: `partially_completed_bright_full_retail_ntu_partial_coverage`
- **Evidence**: `metrics/b5_data_contract.json`、`b5_synthetic_transform.json`、15 run 在线世界云代理 `online_map_proxy_matrix_img01.json/.csv`。Bright 通过 C++/Python 多遍正式 off 诊断回放补齐并验证 body：660/660 扫描、14,665,863/14,665,863 点、1,286 次重复观测一致、零冲突、源 PCD SHA 与正式 off 相同；三臂使用同一索引和点序，输出 SHA 复验通过。Retail 覆盖 711/1348 扫描（52.7448%）、15,119,632/28,606,587 点（52.8537%）；NTU 覆盖 745/1653 扫描（45.0696%）、8,488,500/19,374,018 点（43.8138%）；两者的三臂部分集合重建和地图代理均已保留，但不是完整序列。合并无 XYZ、offset、点数或位姿冲突，TUM 匹配 dt=0；old-host max/RMS：Bright 1.394/0.247 mm、Retail 1.996/0.386 mm、NTU 1.998/0.381 mm；超 2 mm 或无法定位扫描排除，未降低阈值或用 world PCD 反推。见 `metrics/b5_reconstruction_manifest.json`、`b5_manifest_audit.json`、`b5_body_indices/`、`diagnostic_b5_common_body/`、`b5_common_body_map_<dataset>_full_common_scans.json`。Bright 共同 body 固定面 RMS：geometry vs off 为 5 改善/1 恶化，photo vs geometry 为 1 改善/5 恶化；已知旋转扰动仅 2/6 面单调。所有重建均为共同 body 的 final-host、旧 LIO delta 已烘入，未做逐点重去畸变、未重建颜色，不是绝对精度/后验 host 建图/彩色精度证明。
- **FR-5 补充调查（2026-12-16，进行中）**: 主 app 的 `visual_lite.record_body_xyz` 已确认写出 `point.world` 而非 body，`body/retail_off_body_full_r1` 等目录禁止作为 body 输入；用其误标 XYZ 重建会在 old-host 检查出现 134.43 m 误差并被拒绝，见 `metrics/b5_internal_body_recorder_rejection_20261216.json`。该 CSV 的**原始 R/t 元数据**可独立用于校验外部 `/lio/cloud_body_dense` 的真实 body XYZ：Retail 首遍 1192 扫描/25,410,474 点全部通过，max=1.125e-5 m、RMS=6.207e-7 m、0 拒绝，但 DDS 漏 156 扫描，尚非完整 PCD。TUM 四元数由非严格正交 `state.R` 构造，不能精确还原原始 `T_corrected.R_`；旧 raw-quaternion 校验在中后段出现毫米—厘米差，不能靠放宽 2 mm 阈值解决。最终三臂 TUM 仍来自正式 `lio.tum`，raw R/t 只验证 source old-host，不参与最终位姿或提供 XYZ。完整三数据集 body 覆盖仍未完成，旧 Bright/Retail/NTU 数字继续保留，不得提前标 FR-5 完成。
- **Priority**: medium
- **Depends On**: Task 5, Task 6
- **Description**:
  - 核实每帧原始点时间、传播状态和 delta 修正记录的可用性；实现独立重建清单，明确 `final-host` 与 `per-point re-deskew` 两种坐标语义。
  - 优先从原始 bag/未二次修正的 body 数据重建；若只能使用现有去畸变 body cloud，则仅执行 final-host reconstruction 并明确限制，不冒充完整重去畸变。
  - 用合成匀速旋转/平移、已知点时间和已知轨迹验证没有二次变换；再对代表性完整序列执行 off/geometry/photo 重建。
  - 固定平面芯区、峰检测、法向厚度、前视/侧墙、重复扫描和覆盖率参数，运行已知 0.05°/0.1°/0.2° 旋转扰动及三臂比较。
  - 输出全量重建 PCD 或明确的外部 PCD 清单、评价缓存、指标和代表视图；体素/平面处理仅用于独立评价。
- **Acceptance Criteria Addressed**: AC-5, AC-7
- **Test Requirements**:
  - `rule` TR-8.1: 合成测试中每点只应用声明的时间/位姿变换，数值误差 <1e-6 m（float 点使用声明的更宽松合理容差），world 点不会再次乘轨迹。
  - `rule` TR-8.2: 指标配置在看三臂结果前固定；扰动下主判据单调或明确记录不单调，前视/侧墙和无效平面均有计数。
  - `rule` TR-8.3: 每个报告的重建结果标注 final-host 或 per-point re-deskew、输入 cloud 类型、轨迹来源、是否含旧 delta；缺少逐点时间时不得声称完成完整重去畸变。
  - `rubric` TR-8.4: 地图结论质量；scale 1-5；1=只看 PCD 截图；3=有墙面指标但口径/扰动不全；5=同输入同尺度、扰动、前视/侧墙、覆盖、失败和无真值限制齐全；threshold >=4。

## Task 9: 总汇总、复算与独立审查
- **Status**: `completed_review_pass_with_AC1_AC5_AC6_scope_limitations`
- **Evidence**: `full_validation_summary.json` 已生成；最终 `validate_summary.py --check-paths` 为 188/188 PASS（加入 AC7/AC8 状态后重新生成并复验，最终计数以 `metrics/summary_consistency_check.json` 为准）。`metrics/test_results.json` 记录 CTest 10/10、Python unittest 21/21、B5 合成端到端及 Python 编译全部通过；测试构建含诊断代码，不证明 formal app ABI 兼容。`recompute.sh` 已包含主/严格 NTU 评估和 B4 关联。全新独立终审及多轮复核结论为 `REVIEW_PASS_NO_ACTIONABLE_FINDINGS`，见实验根 `review.md`；AC7/AC8 通过，但 AC1 的 core 来源链、AC5 的 Retail/NTU 完整覆盖、AC6 的完整三数据集 formal 可视化仍按各自部分状态保留。
- **Priority**: high
- **Depends On**: Task 4, Task 5, Task 6, Task 7, Task 8
- **Description**:
  - 生成 `full_validation_summary.json` 和人类可读执行记录，覆盖全部 run、有效/无效状态、三臂重复、NTU ATE/RPE、B4 裁决、B5 指标、可视化、PCD 哈希及未解决限制。
  - 提供从 TUM/CSV/PCD 重新生成关键表格的命令，核对规格 AC-1–AC-7 的证据链接。
  - 更新原 B-Lite tasks/design 的执行状态，明确哪些完成、哪些 no-go、哪些因数据限制未完成；不得把 blocked/cancelled 写成 completed。
  - 跑完整 Release CTest、评估器测试和新增回归，清理临时调试进程；保留实验产物，不删除旧结果。
- **Acceptance Criteria Addressed**: AC-7, AC-8
- **Test Requirements**:
  - `rule` TR-9.1: JSON 可解析且所有引用文件存在；汇总数值能从各 run 的原始 JSON/CSV 重算，失败/无效/缺失数据没有从清单消失。
  - `rule` TR-9.2: 全部既有和新增自动化测试通过，最终二进制/源码哈希与 manifest 一致（或明确记录实验后仅文档/离线工具变化）。
  - `rubric` TR-9.3: 总报告证据边界；scale 1-5；anchors 同 AC-7；threshold >=4；证据为汇总、执行记录和复算日志。

## Task 10: 2026-12-16～17 全量彩色 PCD 复核与历史对齐调查
- **Status**: `completed_diagnosis_no_validated_pose_fix`
- **Priority**: high
- **Depends On**: Task 5, Task 8
- **Evidence**: `history_alignment_20261216/` 保存 13 个关键离线脚本、16 个 JSON、6 个 TXT 指标及 2 张 alpha 显示对比图；完整 PCD、逐扫描缓存、tracks、优化位姿和 recolored PCD 不入库，保留在实验根及 `history_patch_20261216/`。`replay/` 另存完整回放、矩阵和 dense 证据脚本的 2026-12-16 快照，均通过 `bash -n`；其中绝对路径属于原实验机，复用前必须核对，且保留拒绝已有输出目录的保护。全量彩色等价性见 `metrics/color_full_summary.json`，Bright 扫描证据见 `metrics/bright_body_evidence_equivalence.json`，历史 BA 恶化见 `metrics/bk_ba_trackholdout_grid_metrics_v1.txt` 与 `bk_ba_trackholdout_layers_v1.log`。设计文档 2026-12-16～17 节记录全部口径和限制。
- **Completed**:
  - 复核 Bright 660/14,665,863、Retail 1348/28,606,587 点；alpha=255/0 与正式 TUM、XYZ、RGBA 等价，无体素化、空间合并或去重。
  - 补齐 Bright 全序列逐扫描证据并验证 PCD 偏移、顺序和抽样 XYZ；确认 `body_xyz` 目录名不能替代坐标语义核验。
  - 排除 Retail 原始点时间非单调这一主因；量化视觉前后位姿、三臂同序 XYZ 位移、平面层间/层内统计、邻域外推几何和颜色椒盐指标。
  - 完成视觉正向扫描修正、FL2 绝对位姿替换和离线 track-holdout BA 的几何验证；三者均未形成可用修复。BA 只改善未见轨迹重投影，应用后招牌深度 range 与跨扫描 std 恶化，且优化未完全收敛。
  - 确认 alpha=0 黑点显示机制；诊断绘图可跳过 alpha=0，但不删除 PCD 点。alpha 不是白色字标毛边的全部原因。
- **Remaining / Blocked**:
  - 尚无覆盖招牌时段且语义已验证的 `propagate_states_` 或等价 IMU 位姿基准；现有短窗 IMU odom 只覆盖开头约 30 s，不能用于该段 pose basis 终判。
  - Retail/NTU 完整原始 body 覆盖与 per-point re-deskew 仍按 Task 8 的部分状态保留；不得把 final-host/world 缓存称为完整重去畸变。
  - 未执行同 XYZ 的固定绝对深度/邻域一致性/曝光归一化离线重着色对照；未验证新的在线颜色修复。
  - 未修改默认权重、门限、时间偏移、外参或在线历史 patch；没有任何新算法通过完整回归，正式结果未被诊断输出覆盖。
- **Acceptance Boundary**: 本任务完成的是证据收集、否定结果和下一步门槛，不是 AC-5 的完整重建，也不是历史位姿修复成功。任何后续方案仍须同时通过未见轨迹留出、扫描几何和颜色覆盖检查，再跑完整 Bright/Retail 回归并输出全量 PCD。
