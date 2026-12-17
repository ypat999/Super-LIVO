# Debug Session: lidar-ba-drift
- **Status**: [CLOSED]（2026-12-18 方案 E 整体放弃并封存，本调试分支终止；不再推进或新增实验）
- **progress_status**: abandoned (was analyzed)
- **Issue**: NTU eee_03 60–68 s 上 BA 降低 cost/部分局部残差后，独立 Leica prism RMSE 始终差于 5.5951 cm 初值；需要定位可证伪的实现/模型根因并验证最小修复。
- **Disposition**: 最终封存说明与放弃依据见 `solution_e_high_precision_mapping/CLOSURE_20261218.md`；R3 保持 `blocked`，本文仅保留 r382–r525 调试证据，不再更新。
- **Evidence Source**: existing run JSON/CSV/log + targeted existing structured diagnostics; HTTP probe pending
- **Project Root**: /home/ywj/git/Super-LIVO
- **Evidence Directory**: /mnt/c/Users/ypat/AppData/Local/Temp/trae-debug-lidar-ba-drift (Windows: C:\Users\ypat\AppData\Local\Temp\trae-debug-lidar-ba-drift)
- **Debug Server**: pending bounded probe
- **Log File**: if HTTP available, /mnt/c/Users/ypat/AppData/Local/Temp/trae-debug-lidar-ba-drift/trae-debug-log-lidar-ba-drift.ndjson

## Reproduction Steps
1. 使用 `ntu/reference/ntu_eee03_superlio_off_r1.tum` 与 `ntu_eee03_superlio_imu_r375.yaml`。
2. `e_mapping optimize --bag .../eee_03 --start 60 --duration 8 --max-scans 0 --keyframes 9`，分别运行 LVI/LiDAR-only/LiDAR+IMU。
3. `evaluate_ntu_prism.py` 对 GT `ground_truth.csv` 做严格时间关联、prism 杆臂和 SE3 对齐。
4. 当前 pre-fix：initial 5.5951 cm；r377 6.3637 cm；r378 5.7959 cm；r379 6.1299 cm。

## Hypotheses & Verification
| ID | Hypothesis | Likelihood | Effort | Evidence |
|----|------------|------------|--------|----------|
| A | 优化位姿参数化/SE3 更新与 TUM 回写或重建查询约定不一致，导致求解器内 cost 下降但输出轨迹被错误解释 | High | Low | INCONCLUSIVE→未发现错误：四元数确为 xyzw，WorldPoseParameterization 与因子一致；KF/dense 同时刻待最终断言 |
| B | LiDAR 点的参考时刻、外参或 `p_i_reference` 与逐点去畸变/因子残差使用不一致，使状态被错误运动补偿拉偏 | High | Med | CONFIRMED（模型不一致）：点残差绑定最近 KF，最终 dense 按时间插值修正；889 点 dt 中位 0.246 s、max 0.540 s，绑定/连续预测点差 mean 5.96 mm、P95 26.8 mm、max 58.9 mm |
| C | 局部平面地图由初始轨迹冻结且包含当前扫描自身/不一致平面，导致局部残差下降但全局形状和独立轨迹恶化 | High | Med | OPEN：地图冻结已由代码确认；留出扫描泛化尚未量化 |
| D | 视觉观测的像素时刻、相机外参或 landmark/深度初始化存在系统性偏差，视觉 BA 尺度/形状收缩 | Med | Med | OPEN：r377 Sim3 约 0.86% 收缩；与 r378/r379 无视觉退化独立 |
| E | 独立 prism 评价的时间、杆臂、坐标或对齐口径放大/制造了优化后误差 | Low | Low | REJECTED（主要口径）：官方教程核对 T_B_prism、xyzw、GT 两侧 0.1 s 插值、scale=1 SE3；GT time_ns/header 差仅约 0.4 ms。局部 −0.1 s 更优不能单独证明时钟偏移，未据此调参 |

## Log Evidence
- r378 H≈full rank，active 特征值约 416…1.09e7，condition≈2.6e4；不是简单零空间漂移。
- r378 独立 Leica 5.5951→5.7959 cm；r379→6.1299 cm；r377→6.3637 cm。
- r378 点面均值 18.971→18.217 mm，但 dense 连续修正下为 18.382 mm。
- 原始 Ouster `t` 字段 0–99.8 ms，不支持“header 为扫描尾”；B-Lite ESKF 状态在 scan end，TUM 行约 header+0.096 s，时间戳语义未发现整体错位。
- 证据脚本（外部临时目录）：`r381_kf_vs_dense.py`、`r381_origin_time_check.py`、`r381_observability.py`、`r381_continuous_mismatch.py`。

## Verification Conclusion
连续时间修正修复了已确认的 KF 绑定不一致，并在六组 paired 初值比较中全部小幅改善（平均 −2.75 mm）；但 scan 奇偶留出 4.920/7.644 cm、第三轮地图重迭代 5.754 cm，未达到稳定泛化。视觉恶化定位到三角化/初始轨迹图像不一致，而非简单 KLT 缺图、landmark 自由度或短轨道；IMU 初始化修复后仍恶化。R3 未解除，调试会话保持 OPEN。

## r429–r451 Additional Verification

- 多体素平面邻域/KNN、最小量程和严格扫描隔离已实现；r433 未见扫描点面残差小幅下降，但零偏移 Leica 未改善，r430 大邻域反而严重漂移。
- 连续因子真实残差已按时间 bracket 复核：r430 的 Huber cost 下降与中位数下降一致，旧“优化后均值变差”来自错误的最近 KF 诊断口径，不再据此判断求解器异常。
- 六窗口 IMU 时间扫描均为负偏移（约 −0.07…−0.15 s），固定 −0.08 s 的**仅 GT 查询敏感性**使六组连续 LiDAR 的 independent/shared RMSE 全部改善；官方协议仍为 0，物理时钟归属未证实。直接修改 TUM 时间或姿态的 r439/r448/r449 未复现稳定优化收益。
- 视觉 +0.10 s、手眼修正、IMU 继续禁用；末 KF 固定与初值先验没有给出更优 Leica。
- CTest 17/17；r447 与 r382 轨迹完全一致；12 个 fresh run PCD 全量审计通过。详细证据与限制见 `.trae/specs/e-full-mapping-20261214/review.md` 的 r429–r451 段。
- **Status remains [OPEN]; R3 blocked.**

## r458 Archival Checkpoint

- 本轮只做 E 方案文档/源码选择性提交与旧可再生成产物清理，没有新的精度声明。r457 冻结证据清单不被改写；文档更新后的哈希由后续新清单记录。
- 清理保护：r164/r271/r272、历史清单点名资产、冻结 BA 输入、所有 TUM/JSON/CSV/provenance，以及 r453–r456 最新 PCD。删除旧 PCD 不等于重新重建，也不撤销对应历史数值报告中的限制。
- 下一步优先追溯 `ntu_eee03_superlio_off_r1.tum` 的实际生成命令、配置和状态时间，并对照原始 scan header/end time、IMU 覆盖与 Super-LIO `current_time_`。在获得跨窗口一致的独立时间证据前，官方零偏移与 −0.08 s 敏感性结果必须分开报告。
- **Status remains [OPEN]; R3 blocked.**

## r459–r470 Additional Verification

- r460：原始 IMU 与两路 Ouster IMU 的角速率范数最佳同步差约数毫秒，不支持固定 80 ms 传感器时钟偏差；`−0.08 s` 仍仅为 GT 查询敏感性。官方评价公式、GT 时间/坐标和姿态杆臂未发现足以解释 BA 恶化的错误。
- r462–r465：off_r1 轨迹很可能是 LiDAR 原点，使用 `--tum-lidar-origin` 后 eee03 五窗初始 RMSE 在零偏移下四优一劣，在 `−0.08 s` 下全部改善；eee01 原点仍未证实。历史源码/run 目录未完整归档，因此该结论保留版本限制。
- r463/r466/r467：相同原点转换和连续 LiDAR BA 下，五窗 optimized−initial 平均为 **+1.13 mm（官方零偏移）**、**+1.49 mm（−0.08 s 敏感性）**，均只有 100–108 窗口改善。r468 的 GT 方向点积不一致，不能据此认定符号反了。
- r469：`readTum` 仅在输入声明为 LiDAR 原点时右乘 `T_il^-1`；`initial_dense.tum`/`optimized_dense.tum` 由默认 `writeTum(..., false, ...)` 写为 IMU 原点，`initial_lidar.tum`/`optimized_lidar.tum` 才右乘 `T_il`。评价路径没有二次转换。
- r470：受保护复核后实际删除 330 个旧 PCD、231 个普通日志，释放 21,854,650,442 B；r457 35 项资产和三个关键交付仍在。被删 PCD 对应的历史数值报告保留，但原始 payload 需重跑恢复；r463/r466 新 PCD 的完整 source-order 审计仍待完成。
- 下一步不再无目标扫权重：在实际位姿和 `q_a0/q_b0` 上做残差/有限差分与写出轨迹一致性检查，核查 `WorldPoseParameterization`、冻结平面坐标及当前扫描是否污染参考地图，并隔离单 KF 与连续 blend。
- r472：r463/r466 五组 PCD 全部通过 source-order/source-key、有限 XYZ 和 100% 轨迹覆盖审计，零降采样/去重；这不代表地图或轨迹精度通过。
- r473：最近 KF 对照在 60–68 为 6.3863→6.5994 cm（零偏移）、2.4485→2.6868 cm（−0.08 s），比 continuous 更差。独立复算初始/最终 Huber cost 分别为 46.5378619163/43.3401463193，与 Ceres 一致；optimized TUM 可精确复现最终 cost。World-left 更新、自动微分因子和 dense 写回未发现不一致。
- r476–r478：负的 TUM–IMU 角运动时移受转角幅值差污染；LIO 相对转角幅值约为陀螺积分的 0.85–0.94。r477 的方向匹配显示 header 后第一个 TUM 中位 +97.24 ms，符合 scan-end，而非提前一帧。r481 的逐窗杆臂增量近零，官方棱镜向量逐值一致。上述方向均不能作为 80 ms 时钟或错误杆臂修复依据。
- r471：168 份历史 JSON 的 630 个路径字符串仍引用已清理 PCD；数值证据保留，原始 payload 需重跑恢复。
- 当前 Release CTest 17/17；R3 仍未通过，下一步应检查参考地图/平面残差与独立几何真值之间的结构性偏差。
- r484/r485：严格 parity0/1 单独训练仍分别把零偏移 RMSE 推到 8.5986/8.3280 cm，`−0.08 s` 推到 5.3701/6.5864 cm；PCD source-order 全通过但点位移达分米级，最大数米。parity 不是修复。
- r487：由 r473 全量 initial PCD 离线重建的平面法向/质心与冻结观测一致（最大差 9.35e-6 / 4.31e-7 m）；所有曲率 ≤0.0238，曲率与残差相关系数 −0.014。没有证据支持混合体素墙面是主因。最弱法向方向约 `[0.139,-0.990,0.012]`，存在方向可观测性不足，但不能单独解释所有窗口和方向。
- r488：SciPy 独立 SE3 对齐复现 r473 的 initial/optimized/shared RMSE 到 <2e-15，排除自有 Umeyama 实现或评价选择错误。
- 外参调用链复核：E 直接保存 `T_il`；Super-LIO 同口径使用 `R_LI,p_LI`。FAST-LIVO2 的 `setImuToLidarExtrinsic` 虽在内部求逆转置，但 `LIVMapper` 传入的是同一 `extrinsic_R/T`，因此 E 不需要再求逆。未发现新的外参符号 bug，未修改外参。
- r483 旧 B-Lite 回放因缺失 `currentLidarInformationEv` 符号失败，无有效轨迹，不能作为证据。
- r489–r491：同 KF 参考点平均占 32%；默认关闭的同 KF 排除后，零偏移为 6.3830/6.4617 cm（independent/shared），`−0.08 s` 为 2.5740/2.7705 cm，不是稳定修复。
- r492–r503：KF2/KF7 的修正方向可与 Leica 所需方向相反；距离、入射角、初始残差分组和平面质心漂移均未给出单一主因。r502 SciPy 解析梯度与 Ceres 一致，r506 A/A 四条 TUM 和 cost 逐值相同。dense 写回与最近 KF 因子残差 RMS 差约 0.285 cm，不是全部矛盾来源。
- r506：固定 KF 旋转、只优化平移仍为零偏移 6.5828/6.6180 cm，`−0.08 s` 2.6870/2.7751 cm。该开关禁止与 IMU/视觉/光度/深度因子组合。
- r507/r508：58–70 s 上下文、原 60–68 s 评价分别为零偏移 6.2159/6.2240 和 6.3047/6.3101 cm；`−0.08 s` 2.3931/2.4167 和 2.4572/2.4729 cm。仅 r507 单窗约 1.7 mm 改善，未跨窗验证，不能采用。
- r509：训练/参考 parity 完全交叉仍恶化到 7.7238–8.8756 cm（零偏移）和 5.2768–5.6661 cm（−0.08 s），排除“查询点直接参与自身平面”作为唯一原因。
- r497/r510：5 个 fresh run PCD 全部通过全量 source-order/source-key、有限 XYZ、100% 覆盖和零删除审计；最终 CTest 17/17。所有新增实验开关默认 false。
- r512：同一 r473 原点冻结输入上的 IMU 复验有 8 个有效区间；零偏移降至 6.0369/6.1465 cm，但 −0.08 s 升至 2.6856/2.9381 cm，仍不可采用。
- r513/r514：统一 nearest 后，扩展上下文相对同因子基线在 40/60/80/100 改善、120 恶化。相对原始初值，context 零偏移平均 +0.017 mm（2/5 改善），−0.08 s 平均 +0.553 mm（1/5 改善）；r507 单窗收益不能泛化，默认不变。
- r515：本轮 8 个 fresh run 的全量 PCD source/顺序/覆盖/零降采样审计全部通过。
- r516：FL2 LIO-only 全序列 1,810 位姿已归档；自身零偏移局部 paired RMSE 1.56–2.00 cm，−0.08 s 为 2.06–4.69 cm。该诊断不是 E 的精度或独立 ATE。
- r517：新增默认关闭的 `--reference-trajectory`，仅用 query KF 位置做 scale-1 SE3 对齐，不使用 Leica，query 状态不变。窗口拟合 RMSE 3.77–6.92 cm，轨迹存在局部形变和弱 yaw 可观性。
- r518：FL2 参考地图在 60–68 将 residual 降至 405；零偏移为 5.8273/6.0553 cm（independent/shared），−0.08 s 恶化至 4.0726/4.3901 cm。
- r519/r520：角速度估计没有跨窗一致时移；只应用全序列单一 +0.0265896 s 后，零偏移为 6.7530/7.5141 cm，−0.08 s 为 4.4936/5.6089 cm，停止该分支。r518/r520 全量 PCD 审计通过，最终 CTest 17/17。
- **Status remains [OPEN]; R3 blocked.** 不再继续无新结构假设的 parity、时间、杆臂、邻域、上下文、参考轨迹时移或权重扫描；若加入相邻 KF 运动约束，必须先说明噪声/协方差来源并跨窗验证，不能把任意 sigma 当作物理 LIO 量测。

- r522：`inspect_bag.py` 审计真实 eee_03 全 bag。`/imu/imu` 70,475 条解码、header 最大间隔 16.77 ms（阈值 50 ms，超限 0）、header/bag-time 逆序 0、无效 stamp 0；`/os1_cloud_node1/points` 1,814 条、逆序 0、超限 0。QoS offered 为空且未提供 requested profile，为 `not_checked`，不等价完整 QoS 验收。`r522_r473_initial_rot01.json` 是全段 1,376 状态诊断，不是 60–68 窗口结果。
- r523：窗口级旋转区间 RPE 接入 `evaluate_ntu_prism.py`（0.1 s baseline、IMU 陀螺积分参考、gap >0.05 s 拒绝整段）。60–68 官方零偏移：位置 `n=72` initial **6.3863→optimized 6.5994 cm**（shared 6.6177）；旋转 64 pairs initial median/RMS/P90 **0.2844°/0.6273°/0.9887°**、optimized **0.2842°/0.6263°/0.9922°**；yaw initial **0.0429°/0.1352°/0.1940°**、optimized **0.0475°/0.1350°/0.2000°**；IMU 64/64 ok。固定 `−0.08 s` 敏感性位置 `n=70`、**2.4485→2.6868 cm**（shared 2.7337），旋转值相同（不使用 GT 时移）。
- r523：FL2 参考对照旋转口径 r518 optimized **0.2928°/0.6237°/0.9670°**（位置 5.8273 cm）、r520 **0.2809°/0.6246°/0.9872°**（位置 6.7530 cm）。旋转指标量级接近，不能替代位置评价或形成采用依据。
- r523：`aggregate_evaluation.py` 强制 dataset/algorithm_id/config sha/bag/window/protocol/GT shift/paired timestamps 一致才聚合，缺失 algorithm_id 单独隔离、缺关键 provenance 标 `comparable_group=false`；rotation 与位置按 arm 分开聚合。四份报告聚合为 4 组、每组 run_count=1，未伪造重复分布。12 个 Python 回归测试、Release CTest 18/18、`py_compile` 通过。地图 `hf_theta`/`sep_cm` 分层、跨数据集矩阵、RSS/延迟/落盘门禁尚未接入，当前无真实测量，不得标记通过；R3 仍 blocked。

- r524：新增只读采样诊断 `diagnose_map_layers.py`（kNN 厚度、RANSAC 平面带 1 cm 直方图 `sep_cm`、轨迹 3-tap `hf_theta`），不改写输入、禁止输出覆盖输入，仅作几何/运动一致性诊断。真实 r520 60–68 窗口（PCD 1,310,720 行、150k 采样 seed 524；轨迹按 `run_context` 窗口过滤为 72 状态）：局部厚度 initial p50/p90/p95 **23.11/133.44/205.75 mm**、>5cm 30.85%，optimized **25.43/139.25/208.68 mm**、>5cm 33.13%（略恶化）；RANSAC 平面 4（3 多峰、`sep_cm` 4–22 cm）→2（1 多峰、4–12 cm），杂物/平行面可产生峰，不能当作改善；`hf_theta` initial **0.1913°/1.0094°/0.5644°/1.7912°**（median/P90/RMS/max）→optimized **0.1920°/1.0168°/0.5652°/1.7983°**（略增）；全段 dense TUM 1,653 状态不能当窗口结果。新增 5 tests，CTest **19/19**。大扰动/多圈重访偏移、benchmark 矩阵、RSS/延迟/落盘门禁仍未接入；R3 仍 blocked。

- r525：在当前 HEAD（`ef45bba`）Release 重建后跑 `r525_e_geometry_60_68_pcd`（`eee_03` 60–68、9 KF、30 迭代、LiDAR 原点、无 FL2 参考），`ok=1`、cost **46.5379→43.3401**，与 r473 基线逐值一致。产出 `initial/optimized_geometry.pcd` 各 **41,943,292 B / 1,310,720 行 / 80 scan**，`rgb_voxel_size=0`、`spatial_dedup=false`、重复键 0、删除 0 点；全量审计 initial/optimized 逐行 `scan_id/point_id/timestamp` 完全一致，点时间覆盖 1.0。零偏移 6.3863→**6.5994 cm**、`−0.08 s` 2.4485→**2.6868 cm**，旋转 median/RMS/P90 0.2844/0.6273/0.9887→**0.2842/0.6263/0.9922°**，`gate_passed=false`。只证明可完整建图与 PCD 合规，不是精度通过；R3 仍 blocked。

## Final Evidence Gate
- **Evidence Sources**: r382–r422 run JSON/CSV/TUM/PCD、r423 汇总与哈希、外部临时 Python 诊断脚本、CTest 15/15。
- **progress_status**: analyzed
- **Hypothesis Conclusions**:
  - A: REJECTED（主要参数化/顺序错误；投影与 dense/KF 同时刻复核一致）。
  - B: CONFIRMED（最近 KF 绑定与连续 dense 修正不一致；实验性修复有效但未完全泛化）。
  - C: CONFIRMED AS LIMITATION（冻结/自建地图重迭代不稳定，scan 留出结果分裂）。
  - D: CONFIRMED INPUT INCONSISTENCY（多窗口三角化失败/视觉轨迹恶化；具体时间、姿态或外参贡献仍 INCONCLUSIVE）。
  - E: REJECTED（官方评价协议核对一致；GT 时间列差约 0.4 ms）。
  - IMU: 首速度为 0 与运动段重力误用 CONFIRMED AND FIXED；修复后精度仍未通过，IMU 模型整体验证 INCONCLUSIVE。
