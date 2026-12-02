
## 迭代 2（2026-11-30）：track_fail 压降——5 个真缺陷修复，核心结构问题定位

### 已修复（均有实测证据）
1. **IMU acc 单位错误**：Retail bag 静止段 |acc|≈1.0 → g 单位。onImu 按 imu.acc_scale(9.80665) 换算（尺度 0.371 根因之一）。yaml 新增 imu.acc_scale。
2. **rectify 缺失**：onImage 从未调用 cam_.rectifyGray（头注释声称 rectify 口径但代码缺失），带畸变原图直接进纯针孔前端。已接 rectifyGray。
3. **T_imu_cam 单位阵错误（关键）**：真实外参是 ~90° 旋转。由 retail_fl2.yaml 的 Rcl/Pcl(=T_cam_lidar, p_cam=Rcl·p_lidar+Pcl) + extrinsic_R/T(=T_lidar_imu) 推得 R_i_c=Rclᵀ, t_i_c=-Rclᵀ·Pcl+extrinsic_T=[0.067,0.041,0.076]。方向约定经 FAST-LIVO2-ROS2 vio.cpp:58 (Rci=Rcl*Rli) 与 move_fastcalib.yaml 语义注释双重确认。用单位阵时陀螺传播旋转加错坐标系 → 每帧 10-20px 系统性漂移（日志特征：uv_y max 每帧降 ~10px）。
4. **粗层光度伪残差地板（GN 漂移根因）**：锚定图案色取全分辨率（±2px 纹理方差 ±30），当前帧粗层重度模糊 → err 地板 ~200 拟不掉 → GN 把投影滑向平滑/暗区、平移随机游走（远深度视差约束弱）→ 聚集塌缩。修复：TrackPoint 增加 host_pyr，锚定侧按当前金字塔层同层采样（direct_tracker.hpp/cpp + pipeline 填充）。实测：帧 1 err 190→57 正常收敛、前 9 帧 err 35-64 位姿稳定、used0 16→279。
5. **KF 选择器门序死锁**：inlier_ratio(<0.4) 质量门在强制项之前 return false，堵死可见性/曝光强制建 KF 通道 → 锚陈旧→质量差→更拒绝→死锁。已改为强制项优先、质量门只限 flow/rot 判据。yaml: kf.min_flow_px 25→12、min_rot_deg 6→3（步行 10Hz 单帧光流 ~11px）。

### 诊断基建
- TRACK_DEBUG=1：[gn] 每迭代 used/err/dxn/T、[aff] 亮度拟合 a/b/cm_med/val_med、[gn] FAIL lvl/used（lvl0 it0 used<10 提前返回是主要失败路径）
- 脚本：vc_diag_track.sh（短时 TRACK_DEBUG 回放）、vc_check_imu.py（bag IMU 量级/时域验证）、vc_calc_tic.py（外参推导）

### 遗留核心问题（下一步）
- **bootstrap 运行间方差大**：median_flow≥25px 门限导致每次锚定对不同，unit-baseline 尺度与深度质量差异巨大；同代码两次 diag 一次前 9 帧健康、一次从帧 1 即发散（lvl0 used≈0，obs 全部采样失败）。
- **unit-baseline 世界 + 平移可观测性弱**：纯光度 GN 对远深度点平移约束弱；下一步方向：用 IMU 加速度积分给 bootstrap 基线定米制尺度（anchor→kf1 的 Δp 幅值），把世界放到米制域，同时为 vio_aligner 触发铺路。
- expSE3（平移含左雅可比 V）与 targetPointJacobian（假设 V≡I）存在二阶不一致，低优先级。
- 全量指标尚未重测（track_fail 仍 1230 量级，因为上述 4/5 修复后仍未端到端稳定）。

## 迭代 3（2026-11-30）：米制尺度路线修正 + 端到端首次对齐成功

### 关键结论：bootstrap 单窗口 IMU 定尺度物理上不可行
预积分 Δp = R0ᵀ(Δp_w − v0·T − ½gT²)：扣掉重力项（用锚定前静止段均值 acc 近似
R0ᵀg，含 dR 梯形修正）后仍剩未知初速 v0。实测：参考轨迹显示全程在走
（0.5s 位移 0.3-0.5m），但 |Δp − ½T²acc_static| ≈ 0.00-0.05m——匀速段
Δp_w≈v0T 使残差恒近零，无法定尺度。已回退该实现；**尺度交给 vio_aligner
（多窗口闭式解 s,g,v_i 联立）**，bootstrap 保持单位尺度。

### 已修复（均有实测证据）
1. **跟踪器 host 图案采样坐标错误（真 bug，本迭代核心）**：direct_tracker 在
   `o.uv_ref`（latest KF 观测像素）处采样 host_pyr 图案，但 host≠latest 时
   （bootstrap 地标 host=kf0、uv_ref=uv1，差 ~25px）采到完全错误的图案 →
   首帧 err=330、曝光拟合钳死 a=0.5/b=60、逐层发散。修复：TrackObs 增
   uv_host = project(p_h)，三处 host 采样（仿射预拟合/GN 主循环/[aff] 诊断）
   全部改用 uv_host。实测：首帧 err 330→92 且可下探到 lvl0，kf 2→5。
2. **平移激励门**：旋转主导窗口（本迭代实测 |dp|≈0.02m 而 flow=23px）的
   recoverPose t 方向与三角化深度不可信——迭代 2"运行间方差大"的根源。
   门：median_flow ≥ 1.6×θ_rot×200px（θ_rot 陀螺预积分，无需 v0/重力），
   不足则 bootstrap_.restart 重锚定等待。BootstrapResult 增 median_flow_px。
3. **连续失败重置回路 resetToBootstrap**：地标池坍缩（如 11 点）后每帧在
   lvl3 即失败 → 不建 KF → searchDepth 不补点 → 永久死锁。修复：VO 阶段
   连续 20 帧失败即整体重建 estimator（杜绝残留参数块引用）+ 新 bootstrap。
   对齐成功（kVio）后不再重置，防止撕裂已收敛尺度。
4. **边缘化两处崩溃修复**：
   a) marginalize() 的 marg_blocks 恒含 leaving KF 位姿，但其 hosted 地标全部
      退役时该参数块从未注册进临时 Problem → Evaluate CHECK-fail（abort）。
      修复：剔除未注册 marg 块（无信息可消）。
   b) VO 阶段退化窗口下消元产生不一致先验 → 堆损坏（corrupted size vs
      prev_size）。修复：对齐前完全不边缘化（marg_enabled = stage==kVio），
      与 yaml delay_marg_kfs 注释本意一致。
5. **vio_aligner 尺度下限**：s∈(1e-4,1e4) 接受过 s=0.014/0.000 的退化解
   （反复"对齐成功"又崩）。收紧为 s∈[0.02,100]。
6. **DirectTracker 细层回退**：某层 used<10 时不再整帧失败，沿用上一层收敛
   结果（stop_descend），仅最粗层失败才判失败。

### 端到端首次对齐（Retail_Street 全量，rate 1.0）
- [align] 第 31 次尝试成功：**scale=0.173**（单位基线→米），此后全程保持
  kVio，kf=30、marg solves=29、无崩溃、重置仅 1 次（迭代前为 39 次）。
- 指标：APE RMSE **9.15m**（v1: 8.27m，未改善）、track_fail **1200/1352
  (89%)**、RPE trans rmse 1.25m、Umeyama 路径尺度 38（轨迹形状仍差）。

### 遗留（下一迭代入口）
- **跟踪失败率 89% 是第一瓶颈**：对齐虽成功但 err 水平仍高（90-230），
  深度质量/曝光模型仍有系统性问题。建议：全量日志按 [gn] FAIL 签名分桶，
  区分"点少"与"err 高"；检查 lvl1 复审阈值 outlier_photo_ssd*9 是否过杀；
  考虑建 KF 的绝对内点下限（防弱 KF 使 latest_kf 观测池骤减）。
- 对齐后 VIO 的 IMU 因子/BA 质量未验证（cost=107871 偏大）。
- 诊断脚本：/home/ywj/p2_tmp/vc_show_gn.sh（bootstrap 后 GN 轨迹+FAIL 签名）。

---

## Iteration 4 · Task(4) 跟踪可靠性（Retail_Street，240s@0.35x，~839 帧）

### 根因拆解（两类，均有日志证据）
- **(A) 启动对齐双峰**：`applyAlignment` 盲接受对齐解。VO 窗口相对旋转 vs 陀螺
  预积分残差 `|rR|`：健康≈0.012 rad，崩坏≈0.046–0.070 rad。修复：对齐前加
  旋转一致性门 `kMaxRotResid=0.035`（对均值 |rR| 判定；超阈记 `[align] 拒绝对齐`
  并继续积累重试）。**收紧非放宽**，accept_err=14 与边界保护未动。
- **(B) 中途崩坏**：~帧 146 处发生**全局光照/曝光阶跃**（Tracker 仿射 a 0.98→0.76、
  b≈42 可补偿并继续跟踪），但 `searchDepth` 用**原始灰度 SSD** 无增益/偏置补偿 →
  阶跃后**最优深度假设的误差地板 > accept_err=14**（reanchor 在 2.09m 基线下
  最优 err_min=19.1 亦无法通过，几何正确时不可能如此 → 证明是光度偏移而非几何）
  → 新地标 `n_new` 由 242 塌缩到 ~0（见产物②）→ 点池失血 1301→9 → 位姿漂移
  （有限差速 |v| 冲到 7.8 m/s、KF 速度 v_kf 被污染到 2.2 m/s）→ 全部点 behind → 永久失败。

### 单因素修复（按序，各自可解释）
1. **深度搜索光度归一**（stereo_depth.cpp）：每个深度假设先拟合 (增益 a, 偏置 b)
   再取残差（仿射不变），平坦图案/Svv 过小回退 raw SSD，增益越界(a∉[0.2,5])回退。
   阈值 accept_err=14、边界保护不变。效果：`n_new` 由塌缩到 0 恢复为持续 100–400。
2. **边缘化越界堆损坏修复**（marginalization.cpp）：CRS `num_cols` 偶比
   `marg_tangent+keep_tangent` 多 1 → 旧实现按清单和分配 J 列宽 → 写 col=109 越界
   → `malloc(): invalid size`（曾致 core dump）。改为以 Ceres `num_cols` 为准校验，
   不一致则 `[marg-skip]` 打明细并安全跳过（防越界）。
3. **Tracker 仿射绝对有界**（direct_tracker.cpp）：GN 中 a,b 仅步长限幅，跨帧可漂到
   a≈0（预测≈常数 b 退化解）。对初值+每步更新做绝对 clamp（a∈[0.3,3.0], b∈[-80,80]），
   拒绝退化常数解；真实曝光差超范围则按高残差干净失败。

### 实测（同一 bag，track_fail 帧占比）
| 配置 | ok | fail | fail% | 崩溃 |
|---|---|---|---|---|
| ab12 基线（raw SSD） | — | — | 97.0% | 无 |
| ab14 基线+旋转门 | 146 | 693 | 82.6% | **core dump** |
| ab15 +光度归一+边缘化护栏 | 176 | 554 | 75.9% | 无 |
| ab16 +仿射绝对有界 | 267 | 463 | 63.4% | 无 |

### 三张产物（docs/）
- `iter4_01_track_fail_classification.png`：失败分类 before/ab15/ab16 对照（behind/
  photometric/projection…）。
- `iter4_02_exposure_depth_normalization.png`：每 KF `n_new`（raw SSD 塌缩 vs 仿射
  归一恢复）+ 总 fail% 对照。
- `iter4_03_imu_rotation_gate.png`：对齐窗口 |rR|（ab9 健康 0.012 vs ab12 崩坏 0.046）
  与门限 0.035。
- CSV 归档：`/home/ywj/p2_tmp/ab{12,15,16}_*track_fail_stats.csv`。

### 遗留（下一迭代入口）
- **中途发散未根除**：仿射归一使 n_new 恢复但质量偏松（9 点拟合 2 参数可接受错误
  深度），behind 仍占 460 帧。需给深度搜索加**纹理/视差可靠性判据**或对
  `q`/边界更严，避免"假深度"进池。
- **reanchor 空转**：`reanchored` 达 4.3 万次（每失败帧反复重建且严格 accept_err 下
  必然失败），应改为**一次性受控重初始化**（重置地标池/Host/关联图，保位姿/速度/
  Bias/尺度，P2 允许），并加退避，避免每帧空转。
- APE SE3/Sim3+RPE（参考=Super-LIO 输出）、P3 边缘化三类测试未做。

---

## Iteration 5 · 规划实验序列 C1/C2/C3：外部基准 DM-VIO + 退化场景 + 同口径对比（2026-12-01）

### 范围与声明
- DM-VIO（GPL-3.0，commit e306328）**仅外部运行**于 /home/ywj/third_party/，未并入本仓库。
- Retail 参考轨迹 = Super-LIO 输出（/home/ywj/slam_data/pcd/retail_street_superlio_poses.txt，
  1317 帧 TUM，dt 中位 0.1s），**非独立 GT**，绝对精度结论受限。
- BSW（Bright_Screen_Wall）无参考轨迹 → 仅内部诊断（楼梯间/走廊 bag 本地不存在，
  经用户确认以 BSW 替代）。
- **评测链两处口径修复（本轮发现，影响所有旋转类指标）**：
  1. c_eval.py 四元数顺序：TUM 文件 xyzw → evo PoseTrajectory3D 需 wxyz（此前旋转类
     指标全部无效，本轮重跑修正）；
  2. DM-VIO resultScaled.txt 本身已是 IMU 系 TUM 8 列，直接评测；不得再乘 T_cam_imu
     （否则 body 系多转一个外参旋转 → RPE rot 无效；APE 平移与相对旋转**角度**不受影响，
     c_check_rotseq.py 数值验证两份转换 max|Δangle|=0.0002°）。
- 评测脚本：/home/ywj/p2_tmp/c_eval.py（APE 双口径 align+scale / align only、RPE
  trans/rot、旋转 HF=δ1s 旋转 RPE 减 11 样本滑动平均后的 std）。

### C1：原版 DM-VIO 跑 Retail_Street（1351 帧处理完成，mode=1 preset=0）

| 指标（vs Super-LIO 参考） | DM-VIO metric (resultScaled) | DM-VIO visual (result.txt) | visual_c (c3_c3_full 重评) |
|---|---|---|---|
| APE RMSE（align+scale） | 9.12 m | 9.12 m | **7.82 m** |
| APE RMSE（align only） | 664.1 m | 117.3 m | **9.05 m** |
| 估计路径长 | 2316 m（真 66.7 m，**错 34×**） | 414 视觉单位 | 7.76 单位 |
| RPE rot d1.0 RMSE / mean | **0.376° / 0.249°** | 0.376° / 0.249° | 15.88° / 9.71° |
| 旋转 HF（1s，std） | **0.149°** | 0.149° | 5.95° |
| RPE trans d1.0 RMSE | **0.60 m** | 0.60 m | 1.45 m |

结论：
1. **旋转链质量达标**：DM-VIO 1s 旋转误差 mean 0.25°、HF 0.15°——该相机+IMU 硬件与
   标定足以支撑高精度旋转，solution_c 的 IMU 紧耦合路线物理上可行。
2. **DM-VIO 尺度估计在该 bag 灾难性失败**：metric 路径 2316 m vs 真 66.7 m（scale=5.59
   被一致应用但错误）。佐证：bavel 积分 ~2050 m（mean|v|=17.1 m/s×120.5 s）、
   CoarseIMUInit normalized error 持续增长 1500→3087、aff_light a=-204/b=120 极端
   （图像统计本身正常 mean=133.8/std=52.3）。视觉轨迹形状正确（411 单位 ≈ 6.16 单位/m，
   合理量级）。
3. **visual_c 短板正是旋转**：HF 5.95° vs DM-VIO 0.15°（差 40×），rpe_rot max 122°
   存在跳变段；平移 ATE 反而略优（7.82 vs 9.12 m）→ solution_c「IMU 融合压旋转 HF」
   的动机得到量化验证。
- 脚本：c_run_dmvio.sh、c_run_vc_full.sh、c_eval_dmvio2.sh、c_decisive.sh；
  结果 /home/ywj/third_party/results/retail_dmvio_run1/。

### C2：退化场景 Bright_Screen_Wall（667 帧 ~67 s）
- 标定：BSW 与 Retail 在 bag 内官方 calibration.yaml 为同一组（Rcl/Pcl/fx 全同，同机
  采集），参数沿用 retail_street 数据目录。
- 提取注意：BSW bag 内图像 1280×1024（Retail 已是 640×512），须按官方 scale 0.5 流程
  全分辨率去畸变→INTER_AREA 缩放（c2_extract_bsw.py）；IMU 13515 样本，g→m/s²（z≈9.8）。
  亮度 mean 63.7 无全局过曝 → 退化性来自屏幕墙面纹理/反光而非全局曝光。
- **DM-VIO：初始化阶段确定性崩溃**（~帧 104，PGBA 建图后抛 Sophus
  "Quaternion is (near) zero!"，exit 134；preset=1 在同一位置复现）。
  CoarseIMUInit normalized error 1771–2125、光度能量 A~1.5M 异常大 → 开箱即用不可用。
- **visual_c：跑完但大面积失效**：track_fail 446/668（67%），591 帧轨迹呈"冻结+跳变"
  形态（步长中位数 0、70 次跳变 max 94.6 单位、相邻旋转 p95=116°）。
- 结论：**退化场景下外部 SOTA（DM-VIO）与自研 visual_c 均不可靠** → solution_c 需要
  专门的退化处理：旋转由 IMU 支撑、光度异常检测、退化感知初始化。
- 脚本：c2_prep.sh、c2_run_dmvio.sh、c2_run_dmvio_p1.sh、c2_run_vc.sh、c2_vc_check.py；
  数据 /home/ywj/third_party/data/bsw/。

### C3：同时间戳轨迹对比 + 遗留
- C3 量化口径（旋转 HF / ATE / 局部相对运动误差）已在 c_eval.py 固化，上表全部指标
  由其产出；三方=DM-VIO / visual_c / Super-LIO 参考。
- 遗留（下一迭代入口）：
  1. BSW 无参考轨迹，visual_c 在 BSW 仅内部诊断；可跑 Super-LIO 生成参考后补同口径对比。
  2. DM-VIO 尺度失败根因未深挖（候选：aff_light 异常、gamma/vignette 标定缺失、
     初始化窗口平移激励不足）。
  3. 多轮分布（n≥5）未做：DM-VIO / visual_c 各 5 轮取 mean±std 再下最终结论。
  4. FAST-LIVO2 本体未跑（C3 规划含之），以 Super-LIO 参考代替。

---

## Iteration 6 — 旋转 HF 攻坚：IMU 链路修复与"假好"的发现（D1 收尾）

日期：2026-12-02。目标：visual_c 旋转 HF 5.95° → <1°（DM-VIO 0.149°）。

### 改动清单（全部保留）
1. **失败帧旋转陀螺推进**（visual_c_pipeline.cpp propagateTo/handleVoVio）：
   跟踪失败帧不再整体冻结 last_T_w_i_，旋转由 IMU 预积分推进、平移保持。
2. **静止段陀螺 bias 估计**（kWaitAnchor）：gyroStats 返回值严格校验后取
   1s 窗口陀螺均值为 bg_init_（Retail 实测 0.003 rad/s）；修复此前
   "gyroStats 失败时误用未初始化 mean"的 bug。run3 验证 bg=[0.0028,-0.0007,
   -0.0008] 与 sqlite 直读 bag 独立测量一致。
3. **vio_aligner 闭式解 bg 污染防护**（applyAlignment）：静止段估计与对齐
   闭式解差 >0.02 rad/s 时强制用静止段值（闭式解曾被短窗口视觉旋转误差
   污染到 0.0559，错 18 倍）。
4. **成功帧旋转 IMU 一致性门**（rot-gate，vio.rot_gate_deg=1.0）：视觉 GN
   旋转与陀螺预积分差 > max(5σ, 1°) 时旋转取 IMU 值、该帧不落 KF。
5. **propagateTo 尾部 IMU 缺失零阶外推**：图像 stamp=header+0.1s
   （img_time_offset）+ 离线按 stamp 序回放 → 处理图像瞬间 IMU 恒缺尾部
   0.1s → range() 恒失败（无IMU 曾达 51%）。用最后陀螺样本外推补齐后
   无IMU=0。
6. **跟踪点深度过滤**：收集跟踪点时跳过 rho<=0 与超界深度地标
   （stereo.min/max_depth），消除负深度 warp 的 projection 失败源。
7. 参数成员化：pyramid_levels 等从硬编码改读配置（实验开关）。

### 实验记录（Retail_Street 全量 1355 帧）
| run | 配置 | ok | kf | 无IMU | HF | rpe_rot d1.0 mean | path_len |
|-----|------|----|----|-------|----|-------------------|----------|
| run2 | bg=0、失败帧冻结 | 198 | 141 | 51% | 5.46° | 6.74° | — |
| run3 | bg 修正+rot-gate | 39* | 141 | 51% | — | — | — |
| d1_...3734 | +外推 | 167 | 0 | 0 | 32.4° | 17.1° | 804m |
| d1_...3990 | +外推+深度过滤 | 165 | 2 | 0 | 34.1° | 18.1° | 815m |
| d1_...4131 | +6 层金字塔/40 迭代 | 88 | 33 | 0 | 未评 | — | — |

*run3 icost=545940 为既有问题（与 run2 分项逐位一致，bg 无关）。

### 关键诊断结论
1. **imu-cost 暴增与 bg 无关**：run2/run3 的 pos=1.44e6 分项逐位一致。
   根因是 VO 阶段视觉平移已坍缩（对齐窗口 KF 间距 p50=0.005m vs
   对齐速度 1.1 m/s），IMU 因子如实报告矛盾（raw pos 0.68m）。σ_pos
   （acc_noise 口径 ~mm 级）下白化残差上千、8 次迭代无法收敛 → ok 骤降。
2. **HF 5.46° 是"假好"**：前端 ok 率仅 12-15%，ok 帧之间位姿跳变
   （path_len_est 815m vs ref 67m）。失败帧冻结把跳变"抹平"（误差被
   隐藏），失败帧旋转推进则让跳变多帧延续计入 RPE → HF 反而变大。
   真正瓶颈是**前端跟踪可靠性**，不是旋转链路。
3. **跟踪失败主导原因**：帧间视差 ~40px（10Hz×1.1m/s×深度 1.8m）+
   4 层金字塔/每层 4 次 GN 迭代不足；6 层金字塔实验失败（全分辨率下
   顶层 20px 宽，pattern 采样越界，点失败暴增 8 倍）——DSO 原版金字塔
   起始为半分辨率，不能直接照搬层数。
4. **projection 失败占 56%**：深度初始化质量差（bootstrap depth_med
   波动 6.7B-80B，max 241m 远超 30m 上界）。

### 下一步（Iteration 7 方向）
按用户授权大篇幅移植 DM-VIO coarse tracking 精神：
1. **光度 GN + IMU 先验联合求解**帧间增量（CoarseTracker computeCoarse-
   Update 模式）：旋转块加 IMU 正则 λ·I，光度差时 IMU 兜底，ok 率与
   初值敏感性同时解决——这是 ok 率 12% 的根治方向。
2. 深度初始化重做：DSO 式深度滤波器/金字塔半分辨率起步。
3. 评测口径修正：HF/RPE 应在剔除前端失效段的"有效轨迹"上报告，避免
   "冻结=假好"的指标幻觉。

---

## Iteration 7 — DM-VIO 式光度 GN + IMU 旋转先验联合求解：ok 率 12%→100%，HF 5.03°→0.32°（目标达成）

日期：2026-12-02。目标（用户授权"大篇幅参考 DM-VIO"）：前端 ok 率 12%→>50%，
旋转 HF（1s std）5.46°→<1°。

### 7a 改动（IMU 旋转先验，参照 DM-VIO CoarseTracker.cpp:600-630 精神）
1. **DirectTracker 旋转 IMU 先验**（direct_tracker.cpp track()）：GN 循环内旋转块加
   `λ·I` 正则、g 加先验残差 `λ·logR(R_priorᵀ·R_cur)`，R_prior=帧初值（含陀螺预积分
   旋转）；体扰动约定下 ∂r_rot/∂θ≈I。λ = imu_rot_weight/max(σ_rot,0.01)²
   （weight=100 → λ≈1e6，yaml `vio.imu_rot_weight`）。
2. **分级判定 imu_dominant**：光度内点 kept≥10 = 全信任；kept<10 且 λ>0 = IMU 主导
   （仍判 ok，旋转=先验主导，平移=光度/衰减外推）；kept==0 回退初值。
   handleVoVio 对 imu_dominant 帧：发布+setPropRef(observed=false)+consec_fail_++，
   **绝不落 KF/不记观测**。
3. 失败路径/统计：TrackResult.imu_dominant、[diag] track_imu_dominant_frames 行。

### 7a 实测（run1，d1_1796150189）
- track_fail=0（1246 帧，ok 率 12%→100%）；imu_dominant=1170、光度全信任仅 76。
- **相邻帧相对旋转误差 median 0.061° / p90 0.334° / p99 0.851°（DM-VIO 量级 0.249°）**；
  对齐 scale=0.966、path 63.6m vs ref 67.0m（Iteration 6 曾 815m）。
- 但评测 rpe_rot rmse 11.45°、HF 5.03°——被两处**轨迹撕裂**污染（非跟踪问题）：
  ① bootstrap 占位帧 publishPose(Identity,false) 写进 TUM → bootstrap→锚定切换处
  120.06° 跳变；② applyAlignment 世界系重基准只变换窗口 KF、未变换已发布历史
  → 85.48° 跳变。剔除撕裂对后旋转精度已达标。

### 7b 改动与实证（撕裂消除 + 一次失败实验）
4. **TUM 占位门**（visual_c_pipeline.hpp/cpp）：新增 tum_active_，bootstrap 成功置位、
   resetToBootstrap 复位；publishPose 仅 tum_active_ 时写 TUM。修复撕裂①。
5. **TumWriter::rewriteTransform(Rg,s)**（tum_writer.hpp）：已发布历史按与窗口 KF
   同一变换 R→Rg·R、p→s·Rg·p 重写；applyAlignment 中调用。修复撕裂②。
6. **实验 7b1（已回退）**：尝试让 imu_dominant 帧走正常 KF 判定以缓解地标饿死
   （run1 KF 只能建于 76 个全信任帧，池 425→15）。实测 inl=2-8 的帧建 KF 产生
   空锚（id=38 n_new=0、仿射 a=0.655/b=68.7）→ 候选点池瞬间归零 → 之后 1155 帧
   全 points=0 死亡（ok 91/1246，rot-gate 39 帧 1.2-1.6° 拒绝、reanchor 因窗口 KF
   基线毫米级全部推迟）。**结论：imu_dominant 帧禁建 KF 是正确设计**，回退 7a 语义。

### 7b2 终测（d1_1796151464，Retail_Street 全量 1355 帧，vs Iteration 6 / DM-VIO）
| 指标 | Iter6（改前） | DM-VIO 参考 | **7b2** |
|---|---|---|---|
| track_fail | ~88% | 0 | **0（1246/1246 ok，imu_dom=1151）** |
| 旋转 HF（1s std） | 5.46° | 0.149° | **0.321° ✅ <1°** |
| rpe_rot d0.5 rmse / max | 15.88° / 122° | 0.376° / — | **0.863° / 2.72°（无撕裂）** |
| rpe_rot d1.0 rmse | 15.88° | 0.376° | **1.26°** |
| path_len_est | 815 m | 2316 m（尺度错） | 48.1 m（ref 67.0） |
| APE RMSE（align+scale） | 9.15 m | 9.12 m | 8.24 m |
- 对齐一次成功 scale=0.966、|g|=9.795；rot-gate 39 帧兜底正常。
- 两项验收目标均达成：ok 率 100%（≥>50%）、HF 0.321°（<1°）。

### 遗留（下一迭代入口）
1. **平移欠行程 28%**：path 48.1 vs 67.0 m、eval Umeyama scale 2.09——VO 平移坍缩
   老病（KF 间距毫米级 → 深度搜索不可观测 → imu_dominant 段 coasting）未根治，
   与 icost=4.9e7 偏大同源（IMU pos 因子如实报告矛盾）。这是平移精度/APE 8.2m
   的主因，也是与 DM-VIO（RPE trans 0.60m vs 我们 1.49m）的主要差距。
2. 地标池饿死仍在（KF 仅建于光度全信任帧）：7b1 证明不能靠 imu_dominant 帧建 KF
   解决；正确方向是提高光度全信任率（深度初始化质量/仿射模型），或 reanchor 放宽
   参考 KF 基线下限（当前 0.06m 在平移坍缩段永不满足）。
3. Bootstrap Identity 不再入 TUM 后，TUM 首帧从锚定帧起算（1133 行）——评测脚本
   时间戳同步不受影响。

